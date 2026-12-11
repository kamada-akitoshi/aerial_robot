#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
link_guard_core.py — leus の中で回す通信の見張り（link guard）の判断の部分（ROS を使わない．時刻と位置は引数でもらう）．
  元: tmp/1303_link_loss_safety（Fable の設計と試作．DESIGN.md）．2026-11-26 19:39〜19:50，Orin の Claude が本番用に写して直した．
  ユーザー 19:13「安全設計はマスト」，19:39「安全設計やってください」「勝手に戻るとかはなくていいかなあ」．

考え方:
  - Orin は 10 Hz で時刻入りの heartbeat（/link_guard/hb）を出す．leus の時計で heartbeat の古さ（今 - stamp）が stale_s 以内なら「通信は生きている」．
    Orin と leus の時計は chrony で合っている（ずれ 0.02 秒より小さい）．ずれが stale_s を超えると全部の指令を捨てる（機体は動かない側）．
  - PASS（通す）: Orin の nav を，stamp が stale_s 以内の物だけ jsk へ渡す．はさみの指令は通信が生きている間だけ通す．
  - 生きている heartbeat が hold_s 来なければ HOLD: 今の位置で止まる指令を 1 回出し，Orin の nav とはさみの指令は渡さない．
  - HOLD から PASS へは，既定では人が再開（/link_guard/resume．CLI の u を 2 回）を送った時だけ戻る（ユーザー「勝手に戻るとかはなくていい」）．
    再開は，通信が resume_alive_s 続けて生きている時だけ受ける．auto_recover = True なら Fable の形（recover_s 続けて生きていたら戻る）．
  - 切る段（刃を閉じている）で止まったら，open_after_s 後に刃だけ開く（0 なら開かない）．最終接近（もう開いている）では出さない．
  - 自動で待機点へ下がる（retreat_after_s），自動の着陸（land_after_s）は既定 0（使わない）．地上で確かめてから決める．
"""
import math

DISARMED, PASS, HOLD, RETREAT, RETREATED, LANDING = "DISARMED", "PASS", "HOLD", "RETREAT", "RETREATED", "LANDING"
IN_TREE = ("FINAL_APPROACH", "CUT")
HELD = (HOLD, RETREAT, RETREATED)


class LinkGuardCore(object):
    def __init__(self, stale_s=0.5, hold_s=2.0, recover_s=5.0, retreat_after_s=0.0, land_after_s=0.0,
                 open_wait_s=1.5, step_m=0.04, arrive_m=0.03, future_s=0.2, ctx_valid_s=3.0, open_after_s=5.0,
                 auto_recover=False, resume_alive_s=1.0, resume_valid_s=3.0):
        self.open_after_s = float(open_after_s)
        self.opened = False
        self.stale_s, self.hold_s, self.recover_s = float(stale_s), float(hold_s), float(recover_s)
        self.retreat_after_s, self.land_after_s = float(retreat_after_s), float(land_after_s)
        self.open_wait_s, self.step_m, self.arrive_m = float(open_wait_s), float(step_m), float(arrive_m)
        self.future_s, self.ctx_valid_s = float(future_s), float(ctx_valid_s)
        self.auto_recover, self.resume_alive_s, self.resume_valid_s = bool(auto_recover), float(resume_alive_s), float(resume_valid_s)
        self.state = DISARMED
        self.t_last_fresh = None      # 生きている heartbeat を最後に受けた時刻（leus の時計）
        self.t_fresh_since = None     # 生きている heartbeat が続いている始めの時刻
        self.t_lost = None            # HOLD に入った時に控える，最後に生きていた時刻
        self.t_hold = None            # HOLD に入った時刻
        self.ctx = None               # 流れの context（state，standby = (x, y, z, yaw)，open_deg）と受けた時刻
        self.ctx_at_loss = None
        self.t_open = None
        self.t_resume = None          # 人の再開を受けた時刻（leus の時計）
        self.pending_servo = None     # 通さなかったはさみの指令の最後の値（戻った時に 1 回渡す）
        self.n = {"nav_pass": 0, "nav_stale": 0, "nav_blocked": 0, "servo_pass": 0, "servo_blocked": 0, "hold": 0, "retreat": 0,
                  "land": 0, "resume": 0, "resume_refused": 0}
        self.events = []              # (時刻, 文)

    # ---- 入力 ----
    def _fresh(self, stamp, now):
        age = now - stamp
        return -self.future_s <= age <= self.stale_s

    def alive(self, now):
        return self.t_last_fresh is not None and now - self.t_last_fresh <= self.stale_s

    def alive_for(self, now):
        """通信が続けて生きている秒（生きていなければ 0）"""
        if not self.alive(now) or self.t_fresh_since is None:
            return 0.0
        return now - self.t_fresh_since

    def on_hb(self, stamp, now):
        if not self._fresh(stamp, now):
            self.t_fresh_since = None       # 古い heartbeat が届いた = まだ詰まっている
            return
        if self.t_fresh_since is None or (self.t_last_fresh is not None and now - self.t_last_fresh > self.stale_s):
            self.t_fresh_since = now
        self.t_last_fresh = now
        if self.state == DISARMED:
            self._to(PASS, now, "最初の heartbeat")

    def on_ctx(self, ctx, stamp, now):
        """ctx = {"state": "FINAL_APPROACH" など, "standby": (x, y, z, yaw) か None, "open_deg": 数 か None}"""
        if self._fresh(stamp, now) and self.state in (DISARMED, PASS):
            self.ctx = (dict(ctx), now)

    def on_resume(self, stamp, now):
        """人の再開（CLI の u を 2 回）．止めている時に，新しい（stale_s 以内の）求めだけ受ける．通したかを返す"""
        if self.state not in HELD:
            return False
        if not self._fresh(stamp, now):
            self.n["resume_refused"] += 1
            self.events.append((now, "再開の求めが古い（%.1f 秒前）．受けない" % (now - stamp)))
            return False
        self.t_resume = now
        return True

    def on_nav(self, stamp, now):
        """Orin の nav を jsk へ渡してよければ True"""
        if self.state != PASS:
            self.n["nav_blocked"] += 1
            return False
        if not self._fresh(stamp, now):
            self.n["nav_stale"] += 1
            return False
        self.n["nav_pass"] += 1
        return True

    def on_servo(self, deg, now):
        """Orin のはさみの指令を渡してよければ True（時刻が無いので，通信が生きている間だけ通す）"""
        if self.state == PASS and self.alive(now):
            self.n["servo_pass"] += 1
            self.pending_servo = None
            return True
        self.n["servo_blocked"] += 1
        self.pending_servo = float(deg)
        return False

    # ---- 周期（10 Hz 以上）で呼ぶ．pos = (x, y, z)，yaw = 今の機体（leus の中の uav/cog/odom）．返すのはする事の並び ----
    def tick(self, now, pos, yaw):
        acts = []
        if self.state in (DISARMED, LANDING) or self.t_last_fresh is None:
            return acts
        lost = now - self.t_last_fresh
        if self.state == PASS:
            if lost > self.hold_s:
                self.t_lost = self.t_last_fresh
                self.t_hold = now
                self.t_resume = None
                c = self.ctx
                self.ctx_at_loss = c[0] if (c is not None and self.t_last_fresh - c[1] <= self.ctx_valid_s) else None
                self._to(HOLD, now, "heartbeat が %.1f 秒来ない．今の位置で止める．流れの状態 %s" % (lost, (self.ctx_at_loss or {}).get("state")))
                self.n["hold"] += 1
                acts.append(("hold", tuple(pos), yaw))
            return acts
        # ---- HOLD / RETREAT / RETREATED: 戻すか ----
        back = None
        if self.auto_recover:
            if self.alive_for(now) >= self.recover_s:
                back = "heartbeat が %.1f 秒続けて戻った" % self.alive_for(now)
        elif self.t_resume is not None:
            if now - self.t_resume > self.resume_valid_s:
                self.t_resume = None
            elif self.alive_for(now) >= self.resume_alive_s:
                back = "人の再開（通信は %.1f 秒続けて生きている）" % self.alive_for(now)
            # 生きている時間が足りなければ resume_valid_s の間待つ
        if back is not None:
            prev = self.state
            self._to(PASS, now, "%s（%s から）" % (back, prev))
            self.n["resume"] += 1
            if prev == RETREAT:
                acts.append(("hold", tuple(pos), yaw))     # 下がる途中なら今の位置で止めてから流れに返す
            if self.pending_servo is not None:
                acts.append(("servo", self.pending_servo)); self.pending_servo = None
            self.t_open = None
            self.opened = False
            self.t_resume = None
            return acts
        t_in = now - self.t_lost
        in_tree = self.ctx_at_loss is not None and self.ctx_at_loss.get("state") in IN_TREE
        sb = (self.ctx_at_loss or {}).get("standby")
        if (self.state == HOLD and self.open_after_s > 0 and not self.opened and t_in > self.open_after_s
                and (self.ctx_at_loss or {}).get("state") == "CUT" and self.ctx_at_loss.get("open_deg") is not None):
            self.opened = True
            self.events.append((now, "切る段で %.1f 秒戻らない．刃を開く" % t_in))
            acts.append(("servo", float(self.ctx_at_loss["open_deg"])))
            return acts
        if self.state == HOLD and in_tree and self.retreat_after_s > 0 and sb is not None and t_in > self.retreat_after_s:
            self._to(RETREAT, now, "最終接近・切る段で %.1f 秒戻らない．刃を開いて待機点へ下がる" % t_in)
            self.n["retreat"] += 1
            self.t_open = now
            od = self.ctx_at_loss.get("open_deg")
            if od is not None and not self.opened:
                self.opened = True
                acts.append(("servo", float(od)))
            return acts
        if self.state == RETREAT:
            if now - self.t_open < self.open_wait_s:
                return acts                                  # 刃が開くのを待つ
            d = [sb[i] - pos[i] for i in range(3)]
            dist = math.sqrt(sum(v * v for v in d))
            if dist <= self.arrive_m:
                self._to(RETREATED, now, "待機点に下がった（残り %.1f cm）" % (100 * dist))
                acts.append(("hold", (sb[0], sb[1], sb[2]), sb[3]))
            else:
                k = min(1.0, self.step_m / dist)             # 流れの仮想テザーと同じく，今の位置から step_m 先だけを指す
                acts.append(("goto", (pos[0] + k * d[0], pos[1] + k * d[1], pos[2] + k * d[2]), yaw))
            return acts
        if self.land_after_s > 0 and t_in > self.land_after_s and (not in_tree or self.state == RETREATED):
            self._to(LANDING, now, "%.0f 秒戻らない．land" % t_in)
            self.n["land"] += 1
            acts.append(("land",))
        return acts

    def _to(self, s, now, why):
        self.events.append((now, "%s -> %s: %s" % (self.state, s, why)))
        self.state = s
