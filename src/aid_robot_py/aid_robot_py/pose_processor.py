import numpy as np
import cv2
import aidlite
import time
import argparse
from typing import Optional, Tuple, Dict, Any, Union

# ======================= I. 常量与工具函数 (保持不变) =======================

SKELETON = [
    (15, 13), (13, 11), (16, 14), (14, 12), (11, 12),
    (5, 11),  (6, 12),  (5, 6),   (5, 7),   (6, 8),
    (7, 9),   (8, 10),  (1, 2),   (0, 1),   (0, 2),
    (1, 3),   (2, 4),   (3, 5),   (4, 6)
]

def eqprocess(image: np.ndarray, size1: int, size2: int) -> Tuple[np.ndarray, float]:
    """图像预处理：缩放并填充到模型输入尺寸。"""
    h, w, _ = image.shape
    mask = np.zeros((size1, size2, 3), dtype=np.float32)
    scale1 = h / size1
    scale2 = w / size2
    scale = max(scale1, scale2)
    img = cv2.resize(image, (int(w / scale), int(h / scale)))
    mask[:int(h / scale), :int(w / scale), :] = img
    return mask, scale

def iou_xyxy(box1: np.ndarray, box2: np.ndarray) -> float:
    """计算两个边界框 (x1, y1, x2, y2) 之间的 IoU。"""
    xa, ya = max(box1[0], box2[0]), max(box1[1], box2[1])
    xb, yb = min(box1[2], box2[2]), min(box2[3], box2[3])
    inter = max(0, xb - xa) * max(0, yb - ya)
    area1 = (box1[2] - box1[0]) * (box1[3] - box1[1])
    area2 = (box2[2] - box2[0]) * (box2[3] - box2[1])
    return inter / (area1 + area2 - inter + 1e-6)

def nms(dets: np.ndarray, confs: np.ndarray, iou_thres: float) -> np.ndarray:
    """非极大值抑制 (NMS)。"""
    idxs = np.argsort(-confs)
    keep = []
    while idxs.size:
        i = idxs[0]
        keep.append(i)
        if idxs.size == 1: break
        ious = np.array([iou_xyxy(dets[i], dets[j]) for j in idxs[1:]])
        idxs = idxs[1:][ious < iou_thres]
    return np.array(keep)

def scale_coords(coords: np.ndarray, ratio: float) -> np.ndarray:
    """将归一化坐标缩放到原始图像尺寸。"""
    return coords * ratio

# ======================= II. YOLO Pose 模型类 (已优化重关联和预测) =======================

class yolo_pose():
    """YOLO Pose 模型推理和单目标跟踪类。"""
    def __init__(self, 
                 model_path: str, 
                 width: int, 
                 height: int,
                 conf_threshold: float = 0.25,
                 iou_threshold: float = 0.45,
                 show_time: bool = False):
        
        self.width = width
        self.height = height
        self.conf_threshold = conf_threshold
        self.iou_threshold = iou_threshold
        self.blocks = int(height * width * ( 1 / 64 + 1 / 256 + 1 / 1024))
        self.show_process_time = show_time
        
        # Aidlite 模型初始化 (略)
        self.config = aidlite.Config.create_instance()
        # ... [Aidlite 初始化代码保持不变] ...
        self.config.implement_type = aidlite.ImplementType.TYPE_LOCAL
        self.config.framework_type = aidlite.FrameworkType.TYPE_QNN
        self.config.accelerate_type  = aidlite.AccelerateType.TYPE_DSP
        self.config.is_quantify_model = 1

        self.model = aidlite.Model.create_instance(model_path)
        if self.model is None: return

        self.input_shapes  = [[1, self.height, self.width, 3]]
        self.output_shapes = [[1, 51, self.blocks], [1, 1, self.blocks], [1, 4, self.blocks]]
        self.model.set_model_properties(self.input_shapes, aidlite.DataType.TYPE_FLOAT32,
                                self.output_shapes, aidlite.DataType.TYPE_FLOAT32)

        self.interpreter = aidlite.InterpreterBuilder.build_interpretper_from_model_and_config(self.model, self.config)
        if self.interpreter is None or self.interpreter.init() != 0 or self.interpreter.load_model() != 0:
            return

        # 跟踪状态变量
        self.main_id = None
        self.last_bbox: Optional[np.ndarray] = None
        self.missing_count = 0
        self.missing_limit = 45 
        self.track_iou_thresh = 0.4 
        
        # ====== NEW/MODIFIED: 特征跟踪参数 ======
        self.GRID_SIZE = 5 # 使用 5x5 的格子
        self.main_target_feature: Optional[np.ndarray] = None # 75 维 (5*5*3)
        self.feature_update_iou_thresh: float = 0.9 
        self.size_similarity_thresh: float = 0.2 # 边界框尺寸变化容忍度
        
        # ====== NEW: 格子匹配容错参数 ======
        self.grid_match_ratio: float = 0.5 # 至少 50% 的格子必须匹配成功
        self.color_error_thresh: float = 0.25 # 单个格子 RGB 均色误差在 25% 以内 (0-255 像素值)

        # 运动预测变量
        self.last_center: Optional[np.ndarray] = None
        self.last_size: Optional[np.ndarray] = None
        self.last_velocity: Optional[np.ndarray] = np.zeros(2) 
        self.last_timestamp: float = time.time()
        self.avg_dt: float = 1/30.0 
        self.velocity_smoothing_alpha: float = 0.2 

    def __del__(self):
        if hasattr(self, 'interpreter') and self.interpreter is not None:
            self.interpreter.destory()

    def reset_tracker(self, fps: float = 30.0):
        """重置跟踪状态。"""
        # ... [重置代码保持不变] ...
        self.main_id = None
        self.last_bbox = None
        self.missing_limit = int(fps * 1.5)
        self.missing_count = 0
        self.main_target_feature = None
        self.last_center = None
        self.last_size = None
        self.last_velocity = np.zeros(2)
        self.last_timestamp = time.time()
        self.avg_dt = 1/fps if fps > 0 else 1/30.0
        
    def find_largest_person(self, boxes_xyxy: np.ndarray, confs: np.ndarray) -> Optional[Tuple[np.ndarray, float]]:
        # ... [代码保持不变] ...
        if boxes_xyxy is None or len(boxes_xyxy) == 0: return None
        max_area = 0
        best_target = None
        for i, box in enumerate(boxes_xyxy):
            area = (box[2] - box[0]) * (box[3] - box[1])
            if area > max_area:
                max_area = area
                best_target = (box, confs[i])
        return best_target
    
    def _calculate_rgb_feature(self, frame: np.ndarray, bbox_xyxy: np.ndarray) -> np.ndarray:
        """计算 N x N (self.GRID_SIZE) 的 RGB 均值作为特征向量。"""
        x1, y1, x2, y2 = [int(round(c)) for c in bbox_xyxy]
        crop = frame[max(0, y1):min(frame.shape[0], y2), 
                     max(0, x1):min(frame.shape[1], x2)]
        
        if crop.size == 0: 
            return np.zeros(self.GRID_SIZE * self.GRID_SIZE * 3, dtype=np.float32)
        
        h, w, _ = crop.shape
        feature_vector = []
        
        n = self.GRID_SIZE
        for i in range(n): # y 方向
            for j in range(n): # x 方向
                y_start = int(h * i / n)
                y_end = int(h * (i + 1) / n)
                x_start = int(w * j / n)
                x_end = int(w * (j + 1) / n)
                
                patch = crop[y_start:y_end, x_start:x_end]
                
                if patch.size > 0:
                    mean_color = np.mean(patch, axis=(0, 1))
                    feature_vector.extend(mean_color.tolist())
                else:
                    feature_vector.extend([0.0, 0.0, 0.0])
        
        return np.array(feature_vector, dtype=np.float32)

    def _check_feature_match(self, new_feature: np.ndarray) -> bool:
        """
        检查新特征与主特征的匹配度，采用格子容错策略。
        要求：至少 self.grid_match_ratio 的格子，其 R/G/B 均值误差在 self.color_error_thresh 以内。
        """
        if self.main_target_feature is None: return False
        
        main_feat = self.main_target_feature.reshape(-1, 3) # (N*N, 3)
        new_feat = new_feature.reshape(-1, 3) # (N*N, 3)
        
        # 计算每个格子 R/G/B 的绝对误差
        diff = np.abs(main_feat - new_feat)
        
        # 计算 RGB 均值的平均误差 (R+G+B)/3
        # 使用 255 * self.color_error_thresh 作为最大允许误差 (例如 255 * 0.25 = 63.75)
        max_error = 255 * self.color_error_thresh 
        
        # 统计匹配成功的格子数量：三原色误差都必须在阈值内
        # np.all(diff <= max_error, axis=1) 得到 (N*N) 个布尔值，表示每个格子是否匹配
        matches = np.sum(np.all(diff <= max_error, axis=1))
        
        # 匹配成功率
        match_ratio = matches / (self.GRID_SIZE * self.GRID_SIZE)
        
        return match_ratio >= self.grid_match_ratio

    def _update_motion_and_feature(self, frame: np.ndarray, new_bbox: np.ndarray, dt: float, update_feature: bool = False):
        """更新运动状态和特征，update_feature=True时强制更新特征。"""
        current_center = np.array([(new_bbox[0] + new_bbox[2]) / 2, 
                                   (new_bbox[1] + new_bbox[3]) / 2])
        current_size = np.array([new_bbox[2] - new_bbox[0], new_bbox[3] - new_bbox[1]])
        
        # 运动平滑更新
        if self.last_center is not None and dt > 0:
            current_velocity = (current_center - self.last_center) / dt
            alpha = self.velocity_smoothing_alpha
            self.last_velocity = (1 - alpha) * self.last_velocity + alpha * current_velocity
        else:
            self.last_velocity = np.zeros(2) 
        
        self.last_center = current_center
        # 尺寸也进行平滑更新
        if self.last_size is not None:
             self.last_size = (1 - alpha) * self.last_size + alpha * current_size
        else:
             self.last_size = current_size

        # 特征更新：仅在初始化或IoU极高时更新
        if update_feature or self.main_target_feature is None:
             self.main_target_feature = self._calculate_rgb_feature(frame, new_bbox)
        
        self.last_bbox = new_bbox
        self.missing_count = 0

    def predict_frame(self, frame: np.ndarray) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """
        对输入帧进行模型推理，返回边界框和置信度。
        此代码块在历次优化中未作修改，应保持完整。
        """
        try:
            # 1. 预处理
            img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img_input, ratio = eqprocess(img, self.height, self.width)
            img_input = img_input / 255
            img_input = img_input.astype(np.float32)
            
            # 2. 推理
            self.interpreter.set_input_tensor(0, img_input.data)
            self.interpreter.invoke()
            
            # 3. 后处理（解析输出）
            qnn_point = self.interpreter.get_output_tensor(0).reshape(*self.output_shapes[0])
            qnn_conf = self.interpreter.get_output_tensor(1).reshape(*self.output_shapes[1])
            qnn_bbox = self.interpreter.get_output_tensor(2).reshape(*self.output_shapes[2])
            
            # 4. 组合、筛选和NMS
            pred = np.concatenate((qnn_point, qnn_conf, qnn_bbox), axis=1).transpose(0, 2, 1)[0]
            confs_all = pred[:, 51]
            mask = confs_all > self.conf_threshold
            pred = pred[mask]
            confs = confs_all[mask]
            
            if len(pred) == 0: return None, None
            
            b = pred[:, 52:56]
            boxes_xyxy = np.empty_like(b)
            # 中心点 (cx, cy, w, h) 转为 (x1, y1, x2, y2)
            boxes_xyxy[:, 0] = b[:, 0] - b[:, 2] / 2
            boxes_xyxy[:, 1] = b[:, 1] - b[:, 3] / 2
            boxes_xyxy[:, 2] = b[:, 0] + b[:, 2] / 2
            boxes_xyxy[:, 3] = b[:, 1] + b[:, 3] / 2
            
            keep = nms(boxes_xyxy, confs, self.iou_threshold)
            
            if len(keep) == 0: return None, None
            
            boxes_xyxy = boxes_xyxy[keep]
            confs = confs[keep]
            
            # 5. 缩放回原图尺寸
            boxes_scaled = scale_coords(boxes_xyxy, ratio)
            return boxes_scaled, confs
        
        except Exception as e:
            # 打印异常信息以调试
            print(f"Prediction Error: {e}")
            return None, None



    def _predict_bbox(self, dt: float) -> Optional[np.ndarray]:
        """根据平滑后的运动状态预测下一帧的边界框。"""
        if self.last_center is not None and self.last_velocity is not None:
            predicted_center = self.last_center + self.last_velocity * dt
            w, h = self.last_size[0], self.last_size[1] 
            return np.array([
                predicted_center[0] - w / 2,
                predicted_center[1] - h / 2,
                predicted_center[0] + w / 2,
                predicted_center[1] + h / 2
            ])
        return self.last_bbox

    def _check_size_similarity(self, new_box: np.ndarray) -> bool:
        """检查新检测框的尺寸是否与上一个跟踪框相似。"""
        if self.last_size is None: return True
        
        target_w, target_h = self.last_size
        current_w, current_h = new_box[2] - new_box[0], new_box[3] - new_box[1]
        
        # 检查尺寸变化幅度（例如面积或对角线）
        target_area = target_w * target_h
        current_area = current_w * current_h
        area_ratio = min(target_area, current_area) / max(target_area, current_area)
        
        # 检查纵横比 (Aspect Ratio) 变化
        target_ar = target_w / target_h
        current_ar = current_w / current_h
        ar_ratio = min(target_ar, current_ar) / max(target_ar, current_ar)

        # 两个指标都必须相似
        return (area_ratio >= (1.0 - self.size_similarity_thresh)) and \
               (ar_ratio >= (1.0 - self.size_similarity_thresh))

    def _update_tracker_logic(self, frame: np.ndarray, boxes_xyxy: Optional[np.ndarray], confs: Optional[np.ndarray], current_timestamp: float) -> Optional[np.ndarray]:
        """严格执行：IoU 主关联，丢失后全图特征重关联。"""
        
        dt_raw = current_timestamp - self.last_timestamp
        if dt_raw <= 0: dt = self.avg_dt
        else:
            alpha_dt = 0.1
            self.avg_dt = (1 - alpha_dt) * self.avg_dt + alpha_dt * dt_raw
            dt = self.avg_dt
        self.last_timestamp = current_timestamp

        # 1. 初始化主目标
        if self.main_id is None:
            if boxes_xyxy is not None and confs is not None:
                target = self.find_largest_person(boxes_xyxy, confs)
                if target:
                    self.main_id = 0
                    self._update_motion_and_feature(frame, target[0], dt, update_feature=True)
                    return self.last_bbox
            return None

        # 2. 预测下一步位置
        predicted_bbox = self._predict_bbox(dt)
        
        # 3. 尝试与所有检测框进行 IoU 匹配 (检测优先 - 适用于目标未丢失或短暂遮挡)
        best_match_idx = -1
        max_iou = 0.0

        if boxes_xyxy is not None and len(boxes_xyxy) > 0:
            for i, box in enumerate(boxes_xyxy):
                iou_val = iou_xyxy(predicted_bbox, box) 
                if iou_val > max_iou:
                    max_iou = iou_val
                    best_match_idx = i

        # --- A. 成功关联 (IoU 高于 track_iou_thresh) ---
        if max_iou >= self.track_iou_thresh:
            matched_box = boxes_xyxy[best_match_idx]
            
            # 只有 IoU 极高时才更新特征 
            update_feat = max_iou >= self.feature_update_iou_thresh
            self._update_motion_and_feature(frame, matched_box, dt, update_feature=update_feat)
            return self.last_bbox
        
        # --- B. 关联失败 (目标丢失，启用全图特征重关联) ---
        
        # 4. 目标丢失计数
        self.missing_count += 1
        
        # 5. 在丢失宽限期内，使用全图特征重关联
        if boxes_xyxy is not None and len(boxes_xyxy) > 0 and self.missing_count <= self.missing_limit:
            
            best_reassoc_idx = -1
            best_match_count = -1
            
            for i, box in enumerate(boxes_xyxy):
                # 尺寸约束：防止跟丢到尺寸突变的目标 (例如近处路过的小物体)
                if not self._check_size_similarity(box):
                    continue

                # 提取新特征
                current_feature = self._calculate_rgb_feature(frame, box)
                
                # 采用格子容错策略判断匹配
                main_feat = self.main_target_feature.reshape(-1, 3) 
                new_feat = current_feature.reshape(-1, 3) 
                max_error = 255 * self.color_error_thresh 
                
                # 计算匹配成功的格子数量
                matches = np.sum(np.all(np.abs(main_feat - new_feat) <= max_error, axis=1))
                
                # 检查是否满足匹配数量要求
                required_matches = self.GRID_SIZE * self.GRID_SIZE * self.grid_match_ratio
                
                if matches >= required_matches:
                    # 在满足基本要求的框中，选择匹配格子数量最多的那个
                    if matches > best_match_count:
                        best_match_count = matches
                        best_reassoc_idx = i

            if best_reassoc_idx != -1:
                # 重新关联成功
                reassociated_box = boxes_xyxy[best_reassoc_idx]
                
                # 重关联成功，强制更新特征（适应转角或遮挡后的光照）
                self._update_motion_and_feature(frame, reassociated_box, dt, update_feature=True) 
                return self.last_bbox

        # 6. 持续丢失，但仍在宽限期内：使用预测框平滑移动
        if self.missing_count <= self.missing_limit:
            self.last_bbox = predicted_bbox
            return self.last_bbox
        else:
            # 7. 丢失太久，重置跟踪器
            self.reset_tracker(fps=1/self.avg_dt) 
            return None


    def process_frame_and_track(self, frame: np.ndarray) -> Optional[Dict[str, Union[int, float]]]:
        """供外部代码调用的主要方法。"""
        current_time = time.time()
        start_time = current_time 
            
        boxes_xyxy, confs = self.predict_frame(frame)
        
        tracked_bbox = self._update_tracker_logic(frame, boxes_xyxy, confs, current_time)

        end_time = time.time()
        process_time_ms = (end_time - start_time) * 1000

        if tracked_bbox is not None:
            x1, y1, x2, y2 = [int(round(c)) for c in tracked_bbox]
            result = {'x1': x1, 'y1': y1, 'x2': x2, 'y2': y2, 'bbox': tracked_bbox}
            
            if self.show_process_time:
                 result['process_time_ms'] = process_time_ms
                 
            return result
        else:
            return None

# ======================= III. 独立运行/命令行演示 (保持不变) =======================

def parser_args():
    """解析命令行参数。"""
    parser = argparse.ArgumentParser(description="Standalone YOLOv11-pose tracker demo.")
    parser.add_argument('--target_model', type=str, default='11s-poseint8.bin', help="Path to model binary")
    parser.add_argument('--video', type=str, default='video.mp4', help="Input video path or camera index (e.g., 0)")
    parser.add_argument('--width', type=int, default=640, help="Model input width")
    parser.add_argument('--height', type=int, default=640, help="Model input height")
    parser.add_argument('--conf', type=float, default=0.25, help="Confidence threshold for detection")
    parser.add_argument('--iou', type=float, default=0.45, help="NMS IoU threshold")
    parser.add_argument('--show_time', action='store_true', help="Set to True to show per-frame processing time in ms.")
    parser.add_argument('--output', type=str, default=None, help="Path to save the output video (e.g., tracked_output.mp4). If None, no video is saved.")
    return parser.parse_args()

def run_standalone_demo(args):
    """运行跟踪演示的主函数。"""
    model = yolo_pose(args.target_model, args.width, args.height, args.conf, args.iou, show_time=args.show_time)
    if model.interpreter is None:
        print("ERROR: Model interpreter initialization failed.")
        return

    video_source: Union[str, int] = args.video
    try: video_source = int(video_source)
    except ValueError: pass 
    
    cap = cv2.VideoCapture(video_source)
    if not cap.isOpened():
        print(f"ERROR: Cannot open video source {video_source}")
        return

    fps = cap.get(cv2.CAP_PROP_FPS)
    frame_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    frame_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    model.reset_tracker(fps)

    video_writer: Optional[cv2.VideoWriter] = None
    if args.output and frame_w > 0 and frame_h > 0:
        fourcc = cv2.VideoWriter_fourcc(*'XVID') 
        video_writer = cv2.VideoWriter(args.output, fourcc, fps, (frame_w, frame_h))
        if not video_writer.isOpened():
            print(f"WARNING: VideoWriter initialization failed for {args.output}. Output video saving skipped.")
            video_writer = None
    
    print(f"--- Demo Running ---")
    print(f"Source: {args.video} | FPS: {fps:.2f} | Conf/IoU: {args.conf}/{args.iou}")
    if args.output:
        print(f"Saving video output to: {args.output}")

    try:
        while cap.isOpened():
            ret, frame = cap.read()
            if not ret: break

            result_dict = model.process_frame_and_track(frame)

            if result_dict is not None:
                x1, y1, x2, y2 = result_dict['x1'], result_dict['y1'], result_dict['x2'], result_dict['y2']

                color = (0, 255, 0)
                thickness = 2
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, thickness)
                cv2.putText(frame, f"Tracking ID: 1", (x1, y1 - 10), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, thickness)

                output_str = f"x1={x1}, y1={y1}, x2={x2}, y2={y2}"
                if 'process_time_ms' in result_dict:
                    output_str += f" | Time: {result_dict['process_time_ms']:.2f} ms"
                print(output_str)

            if video_writer is not None:
                video_writer.write(frame)

    finally:
        cap.release()
        if video_writer is not None:
            video_writer.release()
        print("Demo finished.")


if __name__ == "__main__":
    args = parser_args()
    run_standalone_demo(args)
