import cv2
import time
from ultralytics import YOLO

def main():
    # 加载YOLO模型
    model = YOLO("best.pt")
    
    # 设置处理频率 (每秒5次)
    process_freq = 5  # Hz
    interval = 1.0 / process_freq
    
    # 创建显示窗口
    cv2.namedWindow("YOLO Detection", cv2.WINDOW_NORMAL)
    
    try:
        while True:
            start_time = time.time()
            
            # 读取图片
            try:
                frame = cv2.imread("./test.jpg")
                if frame is None:
                    print("无法读取图片，请检查路径")
                    time.sleep(interval)
                    continue
            except Exception as e:
                print(f"读取图片错误: {e}")
                time.sleep(interval)
                continue
            
            # 执行目标检测
            results = model(frame)
            
            # 获取检测结果并绘制
            for result in results:
                # 绘制检测框、类别和置信度
                for box in result.boxes:
                    # 获取坐标
                    x1, y1, x2, y2 = box.xyxy[0].tolist()
                    # 获取类别ID和置信度
                    cls_id = int(box.cls[0])
                    conf = float(box.conf[0])
                    # 获取类别名称
                    cls_name = result.names[cls_id]
                    
                    # 绘制矩形框
                    cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
                    
                    # 准备标签文本
                    label = f"{cls_name}: {conf:.2f}"
                    
                    # 获取标签尺寸
                    (label_width, label_height), baseline = cv2.getTextSize(
                        label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
                    
                    # 绘制标签背景
                    cv2.rectangle(
                        frame, 
                        (int(x1), int(y1) - label_height - baseline),
                        (int(x1) + label_width, int(y1)),
                        (0, 255, 0), 
                        cv2.FILLED
                    )
                    
                    # 绘制标签文本
                    cv2.putText(
                        frame, 
                        label, 
                        (int(x1), int(y1) - baseline), 
                        cv2.FONT_HERSHEY_SIMPLEX, 
                        0.5, 
                        (0, 0, 0), 
                        1
                    )
            
            # 显示结果
            cv2.imshow("YOLO Detection", frame)
            
            # 检查是否按下ESC键
            if cv2.waitKey(1) == 27:  # 27是ESC键的ASCII码
                break
                
            # 计算处理时间并等待剩余时间
            processing_time = time.time() - start_time
            if processing_time < interval:
                time.sleep(interval - processing_time)
                
    except KeyboardInterrupt:
        print("程序被用户中断")
    finally:
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
