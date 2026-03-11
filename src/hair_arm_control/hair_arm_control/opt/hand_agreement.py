import struct


class HandAgreement:
    def __init__(self):
        self._cmd_set_finger_pos_all = 0x50
        self._cmd_get_finger_pos_all = 0x0F
        self._cmd_set_finger_pos = 0x4C
        self._cmd_get_finger_pos = 0x0B

        self.__hand_id = 0x02
        self.__master_id = 0x01

    # =============================
    # LRC 校验
    # =============================
    def __calc_lrc(self, frame_bytes):
        lrc = 0
        for b in frame_bytes[2:]:
            lrc ^= b
        return lrc

    # =============================
    # 构造数据帧
    # =============================
    def __build_frame(self, command, data):
        frame = bytearray()
        frame.append(0x55)
        frame.append(0xAA)
        frame.append(self.__hand_id)
        frame.append(self.__master_id)
        frame.append(command)
        frame.append(len(data))
        frame.extend(data)

        lrc = self.__calc_lrc(frame)
        frame.append(lrc)

        return frame

    def OpenHand(self):
        data = bytearray()
        target_pose = [0,0,0,0,0,49500]
        target_speed = [240,240,120,120,120,120]
        for i in range(len(target_pose)):  # 5根手指
            pos = target_pose[i]
            speed = target_speed[i]
            data.append(pos & 0xFF)
            data.append((pos >> 8) & 0xFF)
            data.append(speed)
        frame = self.__build_frame(self._cmd_set_finger_pos_all, data)
        return frame

    def CloseHand(self):
        data = bytearray()
        target_pose = [24000,20000,26000,26000,22000,49500]
        target_speed = [240,240,120,120,120,120]
        for i in range(len(target_pose)):
            pos = target_pose[i]
            speed = target_speed[i]
            data.append(pos & 0xFF)
            data.append((pos >> 8) & 0xFF)
            data.append(speed)
        frame = self.__build_frame(self._cmd_set_finger_pos_all, data)
        return frame
    
    def HandShake(self):
        data = bytearray()
        target_pose = [24000,20000,26000,26000,22000,49500]
        target_speed = [240,240,120,120,120,120]
        for i in range(len(target_pose)):
            pos = target_pose[i]
            speed = target_speed[i]
            data.append(pos & 0xFF)
            data.append((pos >> 8) & 0xFF)
            data.append(speed)
        frame = self.__build_frame(self._cmd_set_finger_pos_all, data)
        return frame

    # =============================
    # 控制单个手指逻辑位置 (0x4C)
    # =============================
    def SetFingerPos(self, finger_id, pos, speed=50):
        data = bytearray()
        data.append(finger_id)
        data.append(pos & 0xFF)
        data.append((pos >> 8) & 0xFF)
        data.append(speed)

        return self.__build_frame(self._cmd_set_finger_pos, data)

    # =============================
    # 查询单个手指逻辑位置 (0x0B)
    # =============================
    def GetFingerPos(self, finger_id):
        data = bytearray()
        data.append(finger_id)
        return self.__build_frame(self._cmd_get_finger_pos, data)

    # =============================
    # 查询所有手指逻辑位置 (0x0F)
    # =============================
    def GetAllFingerPos(self):
        data = bytearray()
        return self.__build_frame(self._cmd_get_finger_pos_all, data)

    # =============================
    # 解析返回帧
    # =============================
    def ParseResponse(self, frame):
        if len(frame) < 7:
            return None
        frame_hex = ' '.join([f"0x{byte:02X}" for byte in frame])
        print(f"frame (16进制): {frame_hex}")
        if frame[0] != 0x55 or frame[1] != 0xAA:
            return None

        data_len = frame[5]
        data = frame[6:6 + data_len]
        data_hex = ' '.join([f"0x{byte:02X}" for byte in data])
        print(f"数据长度data_len: {data_len}")
        print(f"原始data: {data}")
        print(f"data (16进制): {data_hex}")
        # 校验
        if self.__calc_lrc(frame[:-1]) != frame[-1]:
            print("LRC校验失败")
            return None

        return data

    # =============================
    # 解析所有手指逻辑位置返回数据
    # =============================
    def ParseAllFingerPos(self, data, finger_count=6):
        """
        返回：
        {
            finger_id: {
                "target": xxx,
                "current": xxx
            }
        }
        """
        result = {}
        index = 0

        # 前半段是 target
        targets = []
        for i in range(finger_count):
            pos = data[index] | (data[index + 1] << 8)
            targets.append(pos)
            index += 2

        # 后半段是 current
        currents = []
        for i in range(finger_count):
            pos = data[index] | (data[index + 1] << 8)
            currents.append(pos)
            index += 2

        for i in range(finger_count):
            result[i] = {
                "target": targets[i],
                "current": currents[i]
            }

        return result


# =============================
# 示例
# =============================
if __name__ == "__main__":
    hand = HandAgreement()

    # 控制单个手指（例如食指 id=1）
    frame1 = hand.SetFingerPos(finger_id=1, pos=20000, speed=60)
    print("控制单指:", frame1.hex().upper())

    # 查询所有手指
    frame2 = hand.GetAllFingerPos()
    print("查询所有:", frame2.hex().upper())