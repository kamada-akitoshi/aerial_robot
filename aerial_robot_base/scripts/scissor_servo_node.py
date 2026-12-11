#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scissor_servo_node.py — はさみの Dynamixel のノード（2026-11-02．prune_servo_listener.py の置き換え案．ユーザー「サーボをちゃんとしたいね」）．
  受ける話題と角度は今まで通り（/dynamixel/cmd_angle，度）．既定の設定では刃の動きも今まで通りで，状態の記録だけ増える．
  今までのノードとの違い:
    1. 状態を出す: /dynamixel/present_angle，/dynamixel/present_current [mA]，/dynamixel/state（JSON．エラー，トルク，温度，電圧）．~log_dir に CSV も残す．
    2. 指令の失敗とエラー停止を知らせる（今までは Setting angle と出て，実際は動かなかった）．
    3. ~mode current で電流の上限つきの位置制御（Operating Mode 5．Goal Current で力の上限）．既定 position は今まで通りの 3．
    4. ~hold_relief_s > 0: 閉じる向きで電流が ~relief_current_mA 以上のまま続いたら，目標を今の角度へ置き直して押すのをやめる．既定 0 は使わない．
    5. ~auto_recover true: エラー停止したら REBOOT して刃を開く．既定 false．
  飛行中の遅れを増やさないよう，読み出しは 1 回ごとに通信を手放し，指令が来ていたら読むのをやめる（0930 の案の査読 8）．指令を待たせるのは読み出し 1 回まで（8 ms．失敗の時 33 ms．tmp/270 servo_read_time.py）．
  ポートを開いた直後は約 0.4 秒，読み書きが続けて失敗する（tmp/270 servo_open_timeline.py で毎回．原因は未確定）ので，通るようになるまで待ってから設定する．
  モードを変えると Goal Current などが初期値に戻る（XM430-W350 の e-Manual）．モードは変わる時だけ書き，Goal Current はその後に書く．
  ファイル: leus の aerial_robot_base/scripts に置く．dx2lib は同じフォルダ．
  11/07 モード 5 で閉じる側だけ 180° より先へ（ThinkPad の Claude の案．ユーザーが中継）:
    ~max_close_deg（既定 180．~mode current の時だけ 180° より先を受ける．190 なら閉じる目標 185〜190° が使える）．
      dx2lib は起動の時に覚えたモード 3 のまま ±180° で頭打ちにする（DX2LIB の dx2lib_intuitive.cpp の DXL_SetGoalAngleAndVelocity）ので，
      180° で速さごと指令してから Goal Position（116 番地，4 バイト）へ生の位置を書く．角度の読みも生の位置から（180° を越えても続く）．
    ~start_guard_deg（既定 178）: 起動の時の読みがこの外なら動かさない（トルクは切ったまま）．
      限り: 閉じて 180° より先へ押したまま電源を切ると，次の読みは −180〜−176° になり，開いた所（−177.5°）と区別できない．刃を開いてから電源を切る．
    エラー停止の時に ±start_guard_deg の外なら ~auto_recover でも REBOOT しない（REBOOT で多回転の数が消える）．
"""
import csv
import ctypes
import json
import os
import threading
import time

ADDR_MODE, ADDR_TORQUE, ADDR_HWERR, ADDR_GOAL_CUR = 11, 64, 70, 102
ADDR_CUR, ADDR_POS, ADDR_VOLT, ADDR_TEMP = 126, 132, 144, 146
ADDR_VEL_LIMIT = 44         # 11/27: 速さの上限（EEPROM．読むだけ）
ADDR_POS_D_GAIN = 80        # 11/28: 位置の D ゲイン（RAM）．~position_d_gain を付けた時だけ書く
ADDR_PROFILE_VEL = 112      # 11/27: 速さ（0.229 rpm．Velocity Limit（44）を越えられない）．~profile_velocity > 0 の時だけ直接書く
ADDR_GOAL_POS = 116         # 11/07: モード 5 で 180° より先を指令する時に生の位置を書く（dx2lib の角度の関数は ±180° で頭打ち．ThinkPad の測り）


def deg_from_raw(raw):
    """生の位置 -> 角度（2048 = 0°．モード 3 と同じ零点．モード 5 では ±180° を越えても続く）"""
    return (raw - 2048) * 360.0 / 4096.0


def raw_from_deg(a):
    return int(round(2048 + a * 4096.0 / 360.0))


MA_PER_UNIT = 2.69
CUR_LIMIT_UNITS = 1193      # 実機の Current Limit（tmp/270 servo_regs.py）
HW_BITS = {0: "入力電圧", 2: "過熱", 3: "エンコーダ", 4: "電気的衝撃・電源不足", 5: "過負荷"}
SLOW_REGS = (("hw_err", ADDR_HWERR, 1), ("torque", ADDR_TORQUE, 1), ("hw_err", ADDR_HWERR, 1), ("temp", ADDR_TEMP, 1), ("hw_err", ADDR_HWERR, 1), ("volt", ADDR_VOLT, 2))     # 1 周期に 1 つずつ読む


class ScissorCore(object):
    """ROS を使わない部分．D は dx2lib（試験では偽物）．log(level, text) で知らせる"""

    def __init__(self, D, dev, sid, p, log, now=time.time):
        self.D, self.dev, self.id, self.p, self.log, self.now = D, dev, sid, p, log, now
        self.lock = threading.Lock()
        self.pending = threading.Event()
        self.goal = None
        self.hw_err = 0
        self.torque = None
        self.stall_since = None
        self.relieved = False
        self.reboots = 0
        self.last_reboot = -1e9
        self.tick_n = 0
        self.state = {}

    # ---- レジスタ
    def _w(self, addr, val, n):
        err = ctypes.c_uint16(0)
        f = {1: self.D.DX2_WriteByteData, 2: self.D.DX2_WriteWordData, 4: self.D.DX2_WriteLongData}[n]
        return bool(f(self.dev, self.id, addr, val, ctypes.byref(err)))

    def _goal_write(self, angle):
        """角度の指令（ロックの中で呼ぶ）．±180° の内は今まで通り dx2lib（速さも書く）．
        モード 5 で 180° より先（~max_close_deg まで）は，180° で速さごと指令してから Goal Position（116）へ生の位置を書く（11/07）"""
        a = max(-180.0, min(180.0, angle))
        pv = int(self.p.get("profile_velocity", 0))
        if pv > 0:      # 11/27: dx2lib は XM430-W350 の速さを 200（1 秒に 275°）で切り詰める（dx2lib_intuitive.cpp 68，787 行）ので，Profile Velocity（112）と Goal Position（116）を直接書く
            raw = raw_from_deg(angle if self.p["mode"] == "current" else a)
            if self.p["mode"] != "current":
                raw = max(0, min(4095, raw))
            # 11/27 Fable の査読（D1）: 112 が断られても 116 は書く（前は and で 116 を書かず，刃が動かなくなる恐れがあった）．
            #   Profile Velocity と Velocity Limit（44）の関係は e-Manual に書かれていない（未確認）．断られたら 1 回だけ知らせ，速さは前の値のまま角度だけ送る
            if not self._w(ADDR_PROFILE_VEL, pv, 4) and not getattr(self, "_pv_fail_said", False):
                self._pv_fail_said = True
                self.log("warn", "Profile Velocity（112）に %d を書けない（Velocity Limit より大きいと断られる見込み．未確認）．速さは前の値のまま角度だけ送る" % pv)
            ok = self._w(ADDR_GOAL_POS, raw & 0xffffffff, 4)
            return ok if ok else None
        ok = bool(self.D.DXL_SetGoalAngleAndVelocity(self.dev, self.id, a, self.p["velocity"]))
        if ok and a != angle:
            ok = self._w(ADDR_GOAL_POS, raw_from_deg(angle) & 0xffffffff, 4)
        return ok if ok else None

    def _r(self, addr, n, signed=False):
        err = ctypes.c_uint16(0)
        v = {1: ctypes.c_uint8, 2: ctypes.c_uint16, 4: ctypes.c_uint32}[n](0)
        f = {1: self.D.DX2_ReadByteData, 2: self.D.DX2_ReadWordData, 4: self.D.DX2_ReadLongData}[n]
        if not f(self.dev, self.id, addr, ctypes.byref(v), ctypes.byref(err)):
            return None
        x = v.value
        if signed and n == 2 and x >= 0x8000:
            x -= 0x10000
        if signed and n == 4 and x >= 0x80000000:
            x -= 0x100000000
        return x

    def _tries(self, f, n=3):
        for _ in range(n):
            r = f()
            if r is not None and r is not False:
                return r
        return None

    def settle(self):
        """ポートを開いた直後の失敗が終わるまで待つ．通らなければ False"""
        self.p["sleep"](0.6)
        for _ in range(20):
            if self._r(ADDR_TORQUE, 1) is not None:
                return True
            self.p["sleep"](0.1)
        self.log("error", "サーボが応答しない")
        return False

    def setup(self):
        """トルクを切って制御方式を書き，トルクを入れる．失敗なら False"""
        units = int(round(self.p["goal_current_mA"] / MA_PER_UNIT))
        current = self.p["mode"] == "current"
        if current and not 1 <= units <= CUR_LIMIT_UNITS:
            self.log("error", "goal_current_mA %.0f は範囲の外（上限 %.0f mA）" % (self.p["goal_current_mA"], CUR_LIMIT_UNITS * MA_PER_UNIT))
            return False
        with self.lock:
            ok = self._tries(lambda: self._w(ADDR_TORQUE, 0, 1)) is not None
            want = 5 if current else 3
            if ok and self._tries(lambda: self._r(ADDR_MODE, 1)) != want:
                ok = self._tries(lambda: self._w(ADDR_MODE, want, 1)) is not None
            if ok and current:
                ok = self._tries(lambda: self._w(ADDR_GOAL_CUR, units, 2)) is not None
                pos = self._tries(lambda: self._r(ADDR_POS, 4, signed=True))
                if pos is None or not 0 <= pos <= 4095:
                    # モード 5 は多回転．範囲の外のままだと，指令で刃がまるごと 1 回転してしまう
                    self.log("error", "位置 %s が 0〜4095 の外．電流の上限つきでは動かさない（電源を入れ直す）" % pos)
                    return False
            # 11/07: 起動の時の読みが ±start_guard_deg（既定 178°）の外なら動かさない．刃を手で歯の無い所（−177.5° より先）まで押してから
            #   電源を入れると読みが 1 回転で折り返し，開く指令で反対回りに回る（ThinkPad の測り: −199° が +160.8° と読まれ 260° 回った）
            g = float(self.p.get("start_guard_deg", 178.0))
            pos = self._tries(lambda: self._r(ADDR_POS, 4, signed=True)) if ok else None
            if ok and (pos is None or not -g < deg_from_raw(pos) < g):
                self.log("error", "起動の時の角度 %s が ±%.0f° の外．刃が歯の無い所か閉じる止まりの先にあり，読みが折り返している見込み．"
                         "動かさない（トルクを切ったまま，手で刃を −170〜170° の間へ戻してから起こし直す）" % (None if pos is None else "%.1f°" % deg_from_raw(pos), g))
                return False
            ok = ok and self._tries(lambda: self._w(ADDR_TORQUE, 1, 1)) is not None
        if not ok:
            self.log("error", "サーボの設定に失敗")
        return ok

    def shutdown(self):
        with self.lock:
            self._w(ADDR_TORQUE, 0, 1)

    # ---- 指令
    def command(self, angle):
        hi = float(self.p.get("max_close_deg", 180.0)) if self.p["mode"] == "current" else 180.0     # 180° より先はモード 5 だけ（11/07）
        if not -180.0 <= angle <= hi:
            self.log("warn", "角度が範囲の外: %.1f（-180〜%.0f）" % (angle, hi))
            return False
        if self.hw_err:
            self.log("error", "サーボがエラー停止中（%s）なので動かない．指令 %.1f° は届いていない" % (self.err_text(), angle))
        self.pending.set()
        try:
            with self.lock:
                ok = self._tries(lambda: self._goal_write(angle)) is not None
                self.goal, self.stall_since, self.relieved = angle, None, False
        finally:
            self.pending.clear()
        self.log("info" if ok else "error", "Setting angle to %.1f°%s" % (angle, "" if ok else " FAILED（3 回とも応答なし）"))
        return ok

    def err_text(self):
        return "・".join(n for b, n in HW_BITS.items() if self.hw_err >> b & 1) or "0x%02x" % self.hw_err

    # ---- 周期（20 回/秒）
    def _one(self, f):
        """読み出し 1 回．指令が来ていたら読まない"""
        if self.pending.is_set():
            return None
        with self.lock:
            return f()

    def tick(self):
        goal = self.goal
        name, addr, n = SLOW_REGS[self.tick_n % len(SLOW_REGS)]
        self.tick_n += 1
        pos = self._one(lambda: self._r(ADDR_POS, 4, signed=True))     # 11/07: 生の位置から角度（モード 5 で 180° を越えても続く．dx2lib の角度の関数は使わない）
        cur = self._one(lambda: self._r(ADDR_CUR, 2, signed=True))
        val = self._one(lambda: self._r(addr, n))
        if self.pending.is_set():
            return None
        t = self.now()
        s = dict(t=t, angle=None if pos is None else deg_from_raw(pos), current_mA=None if cur is None else cur * MA_PER_UNIT, goal=goal)
        if val is not None:
            s[name] = val * 0.1 if name == "volt" else val
        self.state.update(s)
        if s.get("hw_err") is not None and s["hw_err"] != self.hw_err:
            self.hw_err = s["hw_err"]
            if self.hw_err:
                self.log("error", "サーボがエラー停止した: %s（角度 %s，電流 %s mA）．以後の指令は効かない" % (self.err_text(), s["angle"], s["current_mA"]))
            else:
                self.log("info", "サーボのエラーが消えた")
        if s.get("torque") is not None:
            self.torque = s["torque"]
        self._relief(s, t)
        self._recover(t)
        return self.state

    def _relief(self, s, t):
        rel = self.p.get("hold_relief_s", 0.0)
        if rel <= 0 or self.relieved or s["goal"] is None or s["goal"] <= 0 or s["current_mA"] is None or s["angle"] is None:
            return
        if abs(s["current_mA"]) >= self.p.get("relief_current_mA", 0.0):
            if self.stall_since is None:
                self.stall_since = t
            elif t - self.stall_since >= rel:
                with self.lock:
                    # 読んでいる間に開く指令が来ていたら，それを上書きしない
                    if self.pending.is_set() or self.goal != s["goal"]:
                        return
                    self._goal_write(s["angle"])          # 180° より先で押していても今の角度へ置き直す（11/07）
                    self.relieved = True
                self.log("warn", "閉じる向きに %.1f 秒押し続けた（電流 %.0f mA，角度 %.1f°）．目標を今の角度へ置き直した" % (t - self.stall_since, s["current_mA"], s["angle"]))
        else:
            self.stall_since = None

    def _recover(self, t):
        if not self.p.get("auto_recover", False) or not self.hw_err:
            return
        if t - self.last_reboot < 3.0 or self.reboots >= self.p.get("max_reboots", 3):
            return
        a, g = self.state.get("angle"), float(self.p.get("start_guard_deg", 178.0))
        if a is not None and not -g < a < g:
            # 11/07: REBOOT で多回転の数が消え，例えば 182° が −178° と読まれる（開いた所と区別できない）．自動では戻さない
            if not getattr(self, "recover_refused", False):
                self.log("error", "エラー停止の時の角度 %.1f° が ±%.0f° の外．REBOOT すると読みが 1 回転ずれるので自動では戻さない．"
                         "ノードを止め，手で刃を −170〜170° の間へ戻してから電源を入れ直す" % (a, g))
                self.recover_refused = True
            return
        self.last_reboot, self.reboots = t, self.reboots + 1
        err = ctypes.c_uint16(0)
        self.log("warn", "エラー停止（%s）から戻す: REBOOT %d 回目 -> 刃を開く" % (self.err_text(), self.reboots))
        with self.lock:
            self.D.DX2_Reboot(self.dev, self.id, ctypes.addressof(err))
        self.p["sleep"](1.0)
        self.hw_err = 0
        if self.setup():
            self.command(self.p["open_angle"])


def main():
    import rospy
    from std_msgs.msg import Float64, String
    try:
        import dx2lib as D
    except ImportError:
        # 11/07: ~/kamada_scripts/scissor/ から単独で起こす時（地上の確かめ）は，飛行のノードと同じ dx2lib を読む
        import sys
        sys.path.insert(0, "/home/leus/ros/jsk_aerial_robot_ws/src/jsk_aerial_robot/aerial_robot_base/scripts")
        import dx2lib as D
    rospy.init_node("dynamixel_controller", anonymous=True)
    gp = rospy.get_param
    p = dict(mode=str(gp("~mode", "position")), goal_current_mA=float(gp("~goal_current_mA", 3209.0)), velocity=float(gp("~velocity", 1000.0)), open_angle=float(gp("~open_angle", -170.0)),
             hold_relief_s=float(gp("~hold_relief_s", 0.0)), relief_current_mA=float(gp("~relief_current_mA", 0.0)), auto_recover=bool(gp("~auto_recover", False)), max_reboots=int(gp("~max_reboots", 3)),
             max_close_deg=float(gp("~max_close_deg", 180.0)), profile_velocity=int(gp("~profile_velocity", 0)), start_guard_deg=float(gp("~start_guard_deg", 178.0)), sleep=time.sleep)   # 11/07: モード 5 で閉じる指令の上限，起動の時の読みの確かめ
    port, baud, sid = str(gp("~port", "/dev/ttyACM0")), int(gp("~baud", 57600)), int(gp("~id", 1))
    log_dir = os.path.expanduser(str(gp("~log_dir", "~/servo_logs")))

    def log(level, text):
        {"info": rospy.loginfo, "warn": rospy.logwarn, "error": rospy.logerr}[level]("[scissor] " + text)
    dev = D.DX2_OpenPort(port, baud)
    if not dev:
        rospy.logerr("Could not open COM port.")
        return
    if D.DXL_GetModelInfo(dev, sid).contents.devtype == D.devtNONE:
        rospy.logerr("Device information could not be acquired.")
        D.DX2_ClosePort(dev)
        return
    core = ScissorCore(D, dev, sid, p, log)
    if not core.settle() or not core.setup():
        D.DX2_ClosePort(dev)
        return
    log("info", "Connected: %s．設定 %s" % (D.DXL_GetModelInfo(dev, sid).contents.name.decode(errors="replace"), {k: v for k, v in p.items() if k != "sleep"}))
    # 11/28 09:3x ユーザー「Dゲインさわってもいいけど．そのへんは書き込みできるの？はやくできたらうれしいけど」:
    #   地上で速さ 200 と 240 がどちらも 1 秒に 210° で頭打ち（電流は 40 mA）．位置の D ゲイン（80 番地，RAM）が 4700（e-Manual の初期値は 0）なので，
    #   ~position_d_gain を付けた時だけ起動の時に書く（既定 -1 = 書かない．今まで通り）．RAM なのでサーボの電源を切ると戻る
    pdg = int(gp("~position_d_gain", -1))
    with core.lock:
        if 0 <= pdg <= 16383 and not core._w(ADDR_POS_D_GAIN, pdg, 2):
            log("warn", "位置の D ゲイン（80）に %d を書けなかった．今の値のまま" % pdg)
    with core.lock:     # 11/27: 速さの設定を記録に残す（速い take と遅い take を後で比べる）．Velocity Limit（44 番地，EEPROM）は scissor_speed_regs.py で変える
        speed = dict(profile_velocity=int(p.get("profile_velocity", 0)), velocity_limit=core._r(ADDR_VEL_LIMIT, 4),
                     position_d_gain=core._r(ADDR_POS_D_GAIN, 2))
    log("info", "速さ: profile_velocity %d（0 = dx2lib の 200 で切り詰め），Velocity Limit %s（0.229 rpm），位置の D ゲイン %s%s" % (
        speed["profile_velocity"], speed["velocity_limit"], speed["position_d_gain"], "（%d を書いた）" % pdg if pdg >= 0 else ""))
    if speed["profile_velocity"] > 0 and speed["velocity_limit"] is not None and speed["profile_velocity"] > speed["velocity_limit"]:
        log("error", "profile_velocity %d が Velocity Limit %d より大きい．先に scissor_speed_regs.py set %d（bringup を止めて）．このままでは速さが変わらないか，112 が断られる見込み" % (
            speed["profile_velocity"], speed["velocity_limit"], speed["profile_velocity"]))
    os.makedirs(log_dir, exist_ok=True)
    f = open(os.path.join(log_dir, "servo_%s.csv" % time.strftime("%Y%m%d_%H%M%S")), "w", newline="")
    fields = ("t", "goal", "angle", "current_mA", "hw_err", "torque", "temp", "volt")
    w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
    w.writeheader()
    ang_pub = rospy.Publisher("/dynamixel/present_angle", Float64, queue_size=1)
    cur_pub = rospy.Publisher("/dynamixel/present_current", Float64, queue_size=1)
    st_pub = rospy.Publisher("/dynamixel/state", String, queue_size=1)
    n = [0]

    def on_tick(_e):
        try:
            s = core.tick()
            if not s:
                return
            n[0] += 1
            w.writerow(s)
            if s.get("angle") is not None:
                ang_pub.publish(Float64(s["angle"]))
            if s.get("current_mA") is not None:
                cur_pub.publish(Float64(s["current_mA"]))
            if n[0] % 4 == 0:
                st = {k: s.get(k) for k in fields}
                st.update(speed)
                st_pub.publish(String(data=json.dumps(st)))
                f.flush()
        except Exception as e:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "[scissor] 読み出しの失敗: %s" % e)
    rospy.Subscriber("/dynamixel/cmd_angle", Float64, lambda m: core.command(m.data))
    timer = rospy.Timer(rospy.Duration(0.05), on_tick)
    rospy.spin()
    timer.shutdown()
    core.shutdown()
    D.DX2_ClosePort(dev)
    f.close()


if __name__ == "__main__":
    main()
