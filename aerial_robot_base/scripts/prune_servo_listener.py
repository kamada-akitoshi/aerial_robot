#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import ctypes
import threading
import rospy
from std_msgs.msg import Float64  # 角度データを扱うトピックの型
from dx2lib import *  # dx2libをインポート
# from setting import *  # サンプル共通のポート・ボーレート・ID等

# グローバル変数の初期化
COMPort = "/dev/ttyACM0"
Baudrate = 57600
TargetID = 1
dev = None
lock = threading.Lock()   # 0930 案: 指令（購読のスレッド）と読み出し（タイマーのスレッド）が同じポートを同時に使わないように
cmd_pending = threading.Event()   # 0930 案（査読 8）: 指令を待っている間は読み出しを飛ばす（指令を先に通す）

def angle_callback(msg):
    """
    /dynamixel/cmd_angle トピックを監視し、受信した角度にモータを移動させる
    """
    angle = msg.data  # トピックから受け取った角度データ
    rospy.loginfo(f"Received angle: {angle}°")

    # 角度がDynamixelの範囲内かチェック
    if -180.0 <= angle <= 180.0:
        # Dynamixelの目標角度を設定
        cmd_pending.set()
        try:
            with lock:
                ok = DXL_SetGoalAngleAndVelocity(dev, TargetID, angle, 1000.0)
        finally:
            cmd_pending.clear()
        if ok:
            rospy.loginfo(f"Setting angle to {angle}°")
        else:
            rospy.logwarn(f"Setting angle to {angle}° FAILED (no reply or error from the servo)")   # 0930 案: 書き込みの成否を見る
    else:
        rospy.logwarn(f"Angle out of range: {angle}°. Must be between -180° and 180°.")

def main():
    global dev

    # Dynamixelとの接続を開く
    rospy.loginfo("Opening Dynamixel port...")
    dev = DX2_OpenPort(COMPort, Baudrate)

    if dev is None:
        rospy.logerr("Could not open COM port.")
        return

    # Dynamixelのモデル情報を取得
    if DXL_GetModelInfo(dev, TargetID).contents.devtype == devtNONE:
        rospy.logerr("Device information could not be acquired.")
        DX2_ClosePort(dev)
        return

    rospy.loginfo("Connected to Dynamixel: " +
                  DXL_GetModelInfo(dev, TargetID).contents.name.decode())

    # DynamixelをJointモードに設定
    DXL_SetOperatingMode(dev, TargetID, 3)
    DXL_SetTorqueEnable(dev, TargetID, True)

    # ROSノードの初期化
    rospy.init_node("dynamixel_controller", anonymous=True)
    rospy.Subscriber("/dynamixel/cmd_angle", Float64, angle_callback)
    rospy.loginfo("Subscribed to /dynamixel/cmd_angle")

    # 0930 案: 今の角度と電流を 10 Hz で出す（飛行ノードが「閉じきったか」で切れたかを見るため．指令の受け方は変えない）
    ang_pub = rospy.Publisher("/dynamixel/present_angle", Float64, queue_size=1)
    cur_pub = rospy.Publisher("/dynamixel/present_current", Float64, queue_size=1)

    tick = [0]

    def read_state(_event):
        # 査読 8: 指令が待っていれば飛ばす．角度は毎回（10 Hz）．電流は 11/05 から毎回（10 Hz．元は 5 回に 1 回）．
        # 例外でタイマーのスレッドが止まらないように全部を try で囲む
        if cmd_pending.is_set():
            return
        try:
            tick[0] += 1
            a = ctypes.c_double(0.0)
            c = ctypes.c_double(0.0)
            ok_c = False
            with lock:
                ok_a = DXL_GetPresentAngle(dev, TargetID, ctypes.byref(a))
                if tick[0] % 1 == 0:   # 11/05: 電流も毎回（10 Hz）．閉じるのは約 1.5 秒なので 2 Hz では粗い（ユーザー「飛行中は電流記録だけでいい」）
                    ok_c = DXL_GetPresentCurrent(dev, TargetID, ctypes.byref(c))
            if ok_a:
                ang_pub.publish(Float64(a.value))
            else:
                rospy.logwarn_throttle(5.0, "present angle: no reply from the servo")
            if ok_c:
                cur_pub.publish(Float64(c.value))
        except Exception as e:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "present angle: read failed: %s" % e)

    state_timer = rospy.Timer(rospy.Duration(0.1), read_state)

    # ノードをスピンしてコールバックを有効化
    try:
        rospy.spin()
    except KeyboardInterrupt:
        rospy.loginfo("Shutting down...")

    # トルクディスエーブルとポートのクローズ（0930 案，査読 9: 読み出しのタイマーを先に止め，鍵をかけてから）
    state_timer.shutdown()
    with lock:
        DXL_SetTorqueEnable(dev, TargetID, False)
        DX2_ClosePort(dev)
    rospy.loginfo("Dynamixel port closed.")

if __name__ == "__main__":
    main()
