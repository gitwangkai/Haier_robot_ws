import json
from typing import Optional

def validate_joint_limits(file_path):
    """
    校验JSON文件中joints_rad字段是否超出关节限位范围，同时校验前后帧时间间隔是否符合预设值
    
    参数:
        file_path: JSON日志文件路径（每行一个JSON对象）
    返回:
        无（直接打印校验结果）
    """
    # ========== 配置项 ==========
    # 1. 关节限位范围（7个关节）
    joint_min = [-1.134, 0.0, -0.872, 0.0, -1.483, -0.523, -0.12216]
    joint_max = [3.402, 1.832, 0.872, 1.57, 1.483, 0.523, 0.12216]
    joint_names = [f"关节{i+1}" for i in range(7)]
    
    # 2. 时间间隔校验配置
    expected_interval = 0.01  # 预设的时间间隔（秒），根据你的实际场景修改（比如0.02/0.1）
    interval_tolerance = 0.005  # 允许的误差范围（秒），比如±0.001s
    # ===========================
    
    # 统计变量
    total_lines = 0  # 总行数
    invalid_lines = 0  # 所有无效行数（含关节超限/JSON错误/时间间隔异常）
    invalid_details = []  # 所有无效信息详情
    
    # 时间间隔校验专用变量
    last_timestamp: Optional[float] = None  # 上一帧的时间戳
    time_interval_errors = 0  # 时间间隔异常的行数
    
    try:
        with open(file_path, 'r', encoding='utf-8') as f:
            for line_num, line in enumerate(f, 1):
                total_lines += 1
                line = line.strip()
                if not line:
                    continue  # 跳过空行
                
                # 解析JSON行
                try:
                    data = json.loads(line)
                except json.JSONDecodeError as e:
                    error_msg = f"第{line_num}行JSON格式错误: {e}"
                    print(f"⚠️ {error_msg}")
                    invalid_lines += 1
                    invalid_details.append(error_msg)
                    continue
                
                # ------------- 1. 校验timestamp字段 -------------
                if "timestamp" not in data:
                    error_msg = f"第{line_num}行缺失timestamp字段"
                    print(f"⚠️ {error_msg}")
                    invalid_lines += 1
                    invalid_details.append(error_msg)
                    continue
                
                timestamp = data["timestamp"]
                # 检查timestamp是否为数字
                if not isinstance(timestamp, (int, float)):
                    error_msg = f"第{line_num}行timestamp非数字: {timestamp}"
                    print(f"⚠️ {error_msg}")
                    invalid_lines += 1
                    invalid_details.append(error_msg)
                    continue
                
                # ------------- 2. 校验前后帧时间间隔 -------------
                current_invalid = False  # 标记当前行是否无效
                current_error = []       # 当前行的错误信息
                if last_timestamp is not None:  # 跳过第一帧（无前置帧）
                    time_diff = timestamp - last_timestamp
                    # 检查时间差是否超出预设范围
                    if not (expected_interval - interval_tolerance <= time_diff <= expected_interval + interval_tolerance):
                        time_error_msg = f"时间间隔异常（预设{expected_interval}±{interval_tolerance}s，实际{time_diff:.6f}s）"
                        current_error.append(time_error_msg)
                        current_invalid = True
                        time_interval_errors += 1
                        print(f"⏰ 第{line_num}行（timestamp: {timestamp}）: {time_error_msg}")
                
                # 更新上一帧时间戳（无论当前行是否异常，都更新）
                last_timestamp = timestamp
                
                # ------------- 3. 校验joints_rad字段 -------------
                if "joints_rad" not in data:
                    joint_error_msg = "缺失joints_rad字段"
                    current_error.append(joint_error_msg)
                    current_invalid = True
                else:
                    joints = data["joints_rad"]
                    # 检查joints_rad长度
                    if len(joints) != 7:
                        joint_error_msg = f"joints_rad长度错误（应为7，实际{len(joints)}）"
                        current_error.append(joint_error_msg)
                        current_invalid = True
                    else:
                        # 逐关节校验限位
                        for idx, (val, min_val, max_val, name) in enumerate(zip(joints, joint_min, joint_max, joint_names)):
                            if not isinstance(val, (int, float)):
                                joint_error_msg = f"{name}值非数字: {val}"
                                current_error.append(joint_error_msg)
                                current_invalid = True
                                continue
                            if val < min_val or val > max_val:
                                joint_error_msg = f"{name}超出限位（{min_val}~{max_val}）: {val:.6f}"
                                current_error.append(joint_error_msg)
                                current_invalid = True
                
                # 记录当前行的所有错误
                if current_invalid:
                    invalid_lines += 1
                    invalid_details.append(f"第{line_num}行 timestamp: {timestamp} - {'; '.join(current_error)}")
                    # 打印关节超限的详细信息
                    if len(current_error) > 0 and not "时间间隔异常" in current_error[0]:
                        print(f"❌ 第{line_num}行（timestamp: {timestamp}）: {'; '.join(current_error)}")
        
        # ------------- 打印最终统计结果 -------------
        print("\n" + "="*60)
        print(f"校验完成！")
        print(f"总行数: {total_lines}")
        print(f"有效行数: {total_lines - invalid_lines}")
        print(f"无效行数: {invalid_lines}")
        print(f"其中 - 时间间隔异常行数: {time_interval_errors}")
        print(f"     - 关节相关无效行数: {invalid_lines - time_interval_errors}")
        
        if invalid_details:
            print("\n📋 无效行详情:")
            for idx, detail in enumerate(invalid_details, 1):
                print(f"  {idx}. {detail}")
        else:
            print("✅ 所有数据均符合要求（关节限位+时间间隔）！")
    
    except FileNotFoundError:
        print(f"❌ 错误：文件 {file_path} 不存在！")
    except Exception as e:
        print(f"❌ 未知错误: {e}")

# 主函数调用
if __name__ == "__main__":
    # 替换为你的JSON文件路径
    json_file_path = "joint_angle_log.json"
    # 可根据实际场景修改预设时间间隔（比如0.02s/0.1s）
    validate_joint_limits(json_file_path)