import time
from typing import Optional
from pynput import keyboard

from hand_agreement import HandAgreement

try:
    from PallasSDK import ComPort, Controller
except Exception:
    Controller = None
    ComPort = None


class RobotApp:

    def __init__(self):

        self._ctrl = Controller() if Controller else None
        self._hand = HandAgreement()

        self.port_name = "com2"

        self.current_finger = 1
        self.current_positions = [0, 0, 0, 0, 0,0]

        self.status_ready = False   # ⭐ 必须成功获取状态后才能运动

        self.key_states = {
            'w': False, 's': False,
            'q': False, 'e': False,
            'a': False, 'd': False,
            'space': False, 'esc': False
        }

        self.listener: Optional[keyboard.Listener] = None

        self.step = 2000
        self.pos_min = 0
        self.pos_max = 65535

    # ==========================================
    # 串口
    # ==========================================
    def open_port(self):
        print("正在打开串口...")
        try:
            self._ctrl.ComOpen(self.port_name,
                               ComPort.Com_485,
                               115200, 8, 1, 0, True)
            print("串口已打开")
        except Exception as ex:
            print(f"串口打开失败: {ex}")

    def close_port(self):
        print("关闭串口...")
        try:
            self._ctrl.ComClose(self.port_name)
            print("串口已关闭")
        except Exception:
            pass

    # ==========================================
    # 发送 + 接收
    # ==========================================
    def send_frame(self, frame: bytearray):

        if not self._ctrl:
            return None

        try:
            hex_str = frame.hex().upper()
            self._ctrl.ComSend(self.port_name, hex_str)
            recv = self._ctrl.ComReceive(self.port_name, 1000)

            if not recv:
                return None

            return bytes.fromhex(recv)

        except Exception as e:
            print("通信异常:", e)
            return None

    # ==========================================
    # 查询所有手指
    # ==========================================
    def query_all_status(self):

        frame = self._hand.GetAllFingerPos()
        resp = self.send_frame(frame)

        if not resp:
            print("❌ 未收到返回数据")
            self.status_ready = False
            return False

        data = self._hand.ParseResponse(resp)
        if not data:
            print("❌ 返回帧解析失败")
            self.status_ready = False
            return False

        result = self._hand.ParseAllFingerPos(data, 6)

        print("\n当前所有手指状态:")
        for fid in result:
            print(f"Finger {fid+1} | Target: {result[fid]['target']} | Current: {result[fid]['current']}")
            self.current_positions[fid] = result[fid]['current']

        self.status_ready = True
        print("✅ 状态同步成功，可以开始控制")
        return True

    # ==========================================
    # 增量控制
    # ==========================================
    def move_current_finger(self, delta):

        if not self.status_ready:
            print("⚠ 未获取当前状态，禁止发送控制指令")
            return

        fid = self.current_finger - 1

        new_pos = self.current_positions[fid] + delta
        new_pos = max(self.pos_min, min(self.pos_max, new_pos))

        frame = self._hand.SetFingerPos(fid, new_pos, 50)
        frame_hex = ' '.join([f"0x{byte:02X}" for byte in frame])
        print(f"frame (16进制): {frame_hex} :{fid}")
        resp = self.send_frame(frame)

        if resp:
            self.current_positions[fid] = new_pos
            print(f"Finger {self.current_finger} → {new_pos}")
        else:
            print("❌ 下发失败，控制锁定")
            self.status_ready = False

    def closehand(self):

        if not self.status_ready:
            print("⚠ 未获取当前状态，禁止发送控制指令")
            return
        frame = self._hand.CloseHand()
        resp = self.send_frame(frame)

        if resp:
            print(f"Finger close all ")
        else:
            print("❌ 下发失败，控制锁定")
            self.status_ready = False

    def openhand(self):

        if not self.status_ready:
            print("⚠ 未获取当前状态，禁止发送控制指令")
            return
        frame = self._hand.OpenHand()

        resp = self.send_frame(frame)

        if resp:
            print(f"Finger open all ")
        else:
            print("❌ 下发失败，控制锁定")
            self.status_ready = False
    # ==========================================
    # 键盘
    # ==========================================
    def on_press(self, key):
        try:
            if key.char in self.key_states:
                self.key_states[key.char] = True
        except AttributeError:
            if key == keyboard.Key.space:
                self.key_states['space'] = True
            if key == keyboard.Key.esc:
                self.key_states['esc'] = True

    def on_release(self, key):
        try:
            if key.char in self.key_states:
                self.key_states[key.char] = False
        except AttributeError:
            if key == keyboard.Key.space:
                self.key_states['space'] = False

    # ==========================================
    # 主循环
    # ==========================================
    def run(self):
        self._ctrl.Connect("192.168.3.100")
        print("正在连接机械臂并初始化电源...")
        self._ctrl.SetPowerEnable(True)
        self._robot = self._ctrl.AddRobot(1)
        self._robot.SetFrameType(1)
        self._robot.SetSpeed(50)
        self._robot.SetJogMode(0,False)
        print(f"系统就绪 IsConnected: {self._ctrl.IsConnected()}")
        self.open_port()

        print("\n控制说明:")
        print("q/e : 切换手指 (1~5)")
        print("w/s : 增减位置 (必须先获取状态)")
        print("a/d : 灵巧手关闭 (必须先获取状态)")
        print("space : 获取所有手指状态")
        print("esc : 退出程序\n")

        self.listener = keyboard.Listener(
            on_press=self.on_press,
            on_release=self.on_release)
        self.listener.start()

        # ⭐ 启动时强制获取一次
        print("正在同步当前手指状态...")
        if not self.query_all_status():
            print("⚠ 初始同步失败，请按 space 重试")

        try:
            while True:

                if self.key_states['esc']:
                    break

                if self.key_states['q']:
                    self.current_finger = 6 if self.current_finger <= 1 else self.current_finger - 1
                    print(f"当前控制手指 → {self.current_finger}")
                    time.sleep(0.2)

                if self.key_states['e']:
                    self.current_finger = 1 if self.current_finger >= 6 else self.current_finger + 1
                    print(f"当前控制手指 → {self.current_finger}")
                    time.sleep(0.2)

                if self.key_states['w']:
                    self.move_current_finger(self.step)
                    time.sleep(0.15)

                if self.key_states['s']:
                    self.move_current_finger(-self.step)
                    time.sleep(0.15)

                if self.key_states['a']:
                    self.closehand()
                    time.sleep(0.15)

                if self.key_states['d']:
                    self.openhand()
                    time.sleep(0.15)

                if self.key_states['space']:
                    self.query_all_status()
                    time.sleep(0.5)

                time.sleep(0.02)

        finally:
            self._robot.Abort()
            self._ctrl.SetPowerEnable(False)
            self._ctrl.Disconnect()
            self._ctrl.ResetRobots()
            self.listener.stop()
            self.close_port()
            print("程序已安全退出")


if __name__ == "__main__":
    app = RobotApp()
    app.run()