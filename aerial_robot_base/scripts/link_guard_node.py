#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
link_guard_node.py — leus の中で回す通信の見張り（link guard）の ROS の部分．判断は link_guard_core.py．
  元: tmp/1303_link_loss_safety（Fable）．2026-11-26 19:39〜19:50，Orin の Claude が本番用に直した（ユーザー「安全設計やってください」「勝手に戻るとかはなくていいかなあ」）．
  leus へ写す先: ~/kamada_scripts/link_guard/（link_guard_core.py と同じフォルダ）．leus で人が打って起こす（bringup の後，flow の前）:
    python3 ~/kamada_scripts/link_guard/link_guard_node.py

通り道に入っているかを自分で見分ける（設定の食い違いで危なくならないように）:
  - 流れが ~nav_topic を /gimbalrotor1/uav/nav_orin に替えている（day.sh の LINK_GUARD=on）と，nav_orin が届く -> 通り道に入っている．
    この時だけ，新しい指令を /gimbalrotor1/uav/nav へ渡し，止まった時に今の位置で止める指令と刃を開く指令を出す．
  - nav_orin が来ない（LINK_GUARD=log か 0．流れは今まで通り /gimbalrotor1/uav/nav へ直に送る）-> 記録だけ．
    止めていた時と，捨てていたはずの古い指令の数をログと /link_guard/state に出すだけで，何も送らない．
  - 止まった時に通り道に入っていたかは，止まった瞬間の値を覚えて，その止まりの間ずっと使う．

受ける:  /link_guard/hb（std_msgs/Header．Orin の link_hb.py が 10 Hz），/link_guard/ctx（String の JSON．流れが 2 Hz），
         /link_guard/resume（std_msgs/Header．CLI の u を 2 回），/gimbalrotor1/uav/nav_orin（通り道），/gimbalrotor1/uav/nav（記録だけの時に見る），
         /dynamixel/cmd_angle_orin（通り道の時の流れのはさみ），/gimbalrotor1/uav/cog/odom（leus の中）
出す:    /gimbalrotor1/uav/nav，/dynamixel/cmd_angle，/gimbalrotor1/teleop_command/land（land_after_s > 0 の時だけ），/link_guard/state（5 Hz．JSON）
人の指令（keyboard_command.py，CLI の h，l，f，刃の 1，2，3）は通り道の外で，今まで通り直に効く．
"""
import json
import math
import os
import sys

import rospy
from std_msgs.msg import Header, String, Float64, Empty
from nav_msgs.msg import Odometry
from aerial_robot_msgs.msg import FlightNav

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from link_guard_core import LinkGuardCore, PASS, HELD  # noqa: E402


class LinkGuardNode(object):
    def __init__(self):
        gp = rospy.get_param
        self.force_log = bool(gp("~force_log", False))           # true なら通り道に入っていても何も送らない（確かめ用）
        self.path_window_s = float(gp("~path_window_s", 5.0))     # nav_orin がこの秒数の内に来ていれば通り道に入っている
        self.core = LinkGuardCore(stale_s=gp("~stale_s", 0.5), hold_s=gp("~hold_s", 2.0), recover_s=gp("~recover_s", 5.0),
                                  retreat_after_s=gp("~retreat_after_s", 0.0), land_after_s=gp("~land_after_s", 0.0),
                                  open_after_s=gp("~open_after_s", 5.0), auto_recover=gp("~auto_recover", False),
                                  resume_alive_s=gp("~resume_alive_s", 1.0))
        self.odom = None
        self.odom_rx = 0.0
        self.t_orin_nav = None            # nav_orin を最後に受けた時刻
        self.acting_latched = False       # 止まった瞬間に通り道に入っていたか（その止まりの間使う）
        self.prev_state = self.core.state
        self.me = rospy.get_name()
        self.nav_pub = rospy.Publisher(gp("~nav_out", "/gimbalrotor1/uav/nav"), FlightNav, queue_size=1)
        self.servo_pub = rospy.Publisher(gp("~servo_out", "/dynamixel/cmd_angle"), Float64, queue_size=1)
        self.land_pub = rospy.Publisher(gp("~land_out", "/gimbalrotor1/teleop_command/land"), Empty, queue_size=1)
        self.state_pub = rospy.Publisher("/link_guard/state", String, queue_size=5)
        rospy.Subscriber(gp("~odom", "/gimbalrotor1/uav/cog/odom"), Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber(gp("~hb_topic", "/link_guard/hb"), Header, self.hb_cb, queue_size=50, tcp_nodelay=True)
        rospy.Subscriber(gp("~ctx_topic", "/link_guard/ctx"), String, self.ctx_cb, queue_size=5, tcp_nodelay=True)
        rospy.Subscriber(gp("~resume_topic", "/link_guard/resume"), Header, self.resume_cb, queue_size=5, tcp_nodelay=True)
        rospy.Subscriber(gp("~nav_in", "/gimbalrotor1/uav/nav_orin"), FlightNav, self.nav_orin_cb, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber(gp("~nav_direct", "/gimbalrotor1/uav/nav"), FlightNav, self.nav_direct_cb, queue_size=10, tcp_nodelay=True)
        rospy.Subscriber(gp("~servo_in", "/dynamixel/cmd_angle_orin"), Float64, self.servo_cb, queue_size=10, tcp_nodelay=True)
        self.n_ev = 0
        self.t_state = 0.0
        rospy.Timer(rospy.Duration(0.05), self.tick)
        rospy.logwarn("[link_guard] 起動: 古い指令 %.2f 秒，止める %.1f 秒，再開は %s，切る段で刃を開く %.1f 秒，下がる %.1f 秒，着陸 %.1f 秒（0 は使わない）%s",
                      self.core.stale_s, self.core.hold_s, "自動（%.1f 秒）" % self.core.recover_s if self.core.auto_recover else "人（CLI の u を 2 回）",
                      self.core.open_after_s, self.core.retreat_after_s, self.core.land_after_s, "．force_log（何も送らない）" if self.force_log else "")

    def now(self):
        return rospy.Time.now().to_sec()

    def in_path(self, now):
        return self.t_orin_nav is not None and now - self.t_orin_nav <= self.path_window_s

    def acting(self, now):
        if self.force_log:
            return False
        if self.core.state in HELD:
            return self.acting_latched
        return self.in_path(now)

    def odom_cb(self, m):
        self.odom = m
        self.odom_rx = self.now()

    def hb_cb(self, m):
        self.core.on_hb(m.stamp.to_sec(), self.now())

    def ctx_cb(self, m):
        try:
            d = json.loads(m.data)
            self.core.on_ctx({"state": d.get("state"), "standby": d.get("standby"), "open_deg": d.get("open_deg")}, float(d["stamp"]), self.now())
        except Exception as e:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "[link_guard] ctx を読めない: %s", e)

    def resume_cb(self, m):
        now = self.now()
        ok = self.core.on_resume(m.stamp.to_sec(), now)
        rospy.logwarn("[link_guard] 人の再開を受けた: %s（状態 %s，通信が続けて生きている %.1f 秒）", "受けた" if ok else "受けない", self.core.state, self.core.alive_for(now))

    def nav_orin_cb(self, m):
        now = self.now()
        self.t_orin_nav = now
        if self.core.on_nav(m.header.stamp.to_sec(), now) and self.acting(now):
            self.nav_pub.publish(m)

    def nav_direct_cb(self, m):
        """記録だけの時（流れが直に送っている）に，捨てていたはずの古い指令と止めていたはずの指令を数える"""
        try:
            if m._connection_header.get("callerid") == self.me:      # 自分が出した物は数えない
                return
        except Exception:  # noqa: BLE001
            pass
        now = self.now()
        if self.in_path(now):
            return
        self.core.on_nav(m.header.stamp.to_sec(), now)

    def servo_cb(self, m):
        now = self.now()
        if self.core.on_servo(m.data, now) and self.acting(now):
            self.servo_pub.publish(m)

    def _nav(self, pos, yaw):
        m = FlightNav()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "world"
        m.control_frame = FlightNav.WORLD_FRAME
        m.target = FlightNav.COG
        m.pos_xy_nav_mode = FlightNav.POS_VEL_MODE     # 流れと同じ形（jsk の同じ通り道を使う）．速さは 0
        m.yaw_nav_mode = FlightNav.POS_VEL_MODE
        m.pos_z_nav_mode = FlightNav.POS_MODE          # roll，pitch の mode は 0 のまま = 触らない
        m.target_pos_x, m.target_pos_y, m.target_pos_z = pos
        m.target_yaw = yaw
        return m

    def tick(self, _ev):
        now = self.now()
        if self.odom is None or now - self.odom_rx > 0.5:
            if self.core.state != "DISARMED":
                rospy.logerr_throttle(2.0, "[link_guard] leus の中の odom が来ない．何も出さない")
            self._pub_state(now)
            return
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        before = self.core.state
        acts = self.core.tick(now, (p.x, p.y, p.z), yaw)
        if before == PASS and self.core.state in HELD:
            self.acting_latched = (not self.force_log) and self.in_path(now)      # 止まった瞬間に通り道に入っていたか
        act = self.acting(now)        # 止めている間は止まった瞬間の値，戻った後（と普段）は今 nav_orin が来ているか
        for a in acts:
            rospy.logwarn("[link_guard] %s%s", "" if act else "（記録だけ．送らない）", a)
            if not act:
                continue
            if a[0] in ("hold", "goto"):
                self.nav_pub.publish(self._nav(a[1], a[2]))
            elif a[0] == "servo":
                self.servo_pub.publish(Float64(data=a[1]))
            elif a[0] == "land":
                self.land_pub.publish(Empty())
        while self.n_ev < len(self.core.events):
            rospy.logwarn("[link_guard] %s", self.core.events[self.n_ev][1])
            self.n_ev += 1
        self._pub_state(now)

    def _pub_state(self, now):
        if now - self.t_state < 0.2:
            return
        self.t_state = now
        c = self.core
        lost = -1.0 if c.t_last_fresh is None else now - c.t_last_fresh
        held_s = (now - c.t_hold) if (c.state in HELD and c.t_hold is not None) else 0.0
        self.state_pub.publish(String(data=json.dumps({
            "stamp": round(now, 3), "state": c.state, "hb_age_s": round(lost, 2), "alive_for_s": round(c.alive_for(now), 1),
            "held_s": round(held_s, 1), "acting": bool(self.acting(now)), "in_path": bool(self.in_path(now)),
            "wait_resume": bool(c.state in HELD and not c.auto_recover), "n": c.n}, ensure_ascii=False)))


if __name__ == "__main__":
    rospy.init_node("link_guard")
    LinkGuardNode()
    rospy.spin()
