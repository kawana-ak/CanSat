import time
from picamera2 import Picamera2
from picamera2.devices import IMX500
from picamera2.devices.imx500 import NetworkIntrinsics, postprocess_nanodet_detection
from picamera2.devices.imx500.postprocess import scale_boxes
import numpy as np
from param_zero import Param

# モデル
MODEL_PATH = "/home/raspberrypi/CanSat2026/aiCam/network.rpk"
# 検出のしきい値
CONF_THRESHOLD = 0.3
# 1秒間に処理するコマ数（実測でAI推論15FPSを確認）
FPS = Param.AICAM_FPS
# 重なりを排除するしきい値
IOU_THRESHOLD = 0.65

class AIcam:
    imx500 = None
    cam = None
    config = None
    intrinsics = None  # クラス変数として保持

    @classmethod
    def init(cls):
        print("AIcamの初期化を開始します...")
        cls.imx500 = IMX500(MODEL_PATH)
        
        # 【重要】intrinsicsがなければ自分で新設する（Nanodet対策）
        cls.intrinsics = cls.imx500.network_intrinsics
        if not cls.intrinsics:
            cls.intrinsics = NetworkIntrinsics()
            cls.intrinsics.task = "object detection"

        cls.intrinsics.bbox_order = "xy"
        cls.intrinsics.bbox_normalization = True
        cls.intrinsics.inference_rate = FPS
        cls.intrinsics.update_with_defaults()

        cls.cam = Picamera2(cls.imx500.camera_num)
        cls.config = cls.cam.create_preview_configuration(
            controls={"FrameRate": FPS},
            buffer_count=12
        )

        if cls.intrinsics.preserve_aspect_ratio:
            cls.imx500.set_auto_aspect_ratio()
            
        print("AIcamの初期化が完了しました。")

    """""
    @classmethod
    def get_target(cls):
        metadata = cls.cam.capture_metadata()
        np_outputs = cls.imx500.get_outputs(metadata, add_batch=True)

        if np_outputs is None:
            return None

        input_w, input_h = cls.imx500.get_input_size()

        # Nanodetモデルかどうかの自動判別解読ロジック
        if cls.intrinsics.postprocess == "nanodet":
            res = postprocess_nanodet_detection(
                outputs=np_outputs[0],
                conf=CONF_THRESHOLD,
                iou_thres=IOU_THRESHOLD,
                max_out_dets=10
            )[0]
            boxes, scores, classes = res
            boxes = scale_boxes(boxes, 1, 1, input_h, input_w, False, False)
        else:
            # 標準モデルの場合
            boxes, scores, classes = np_outputs[0][0], np_outputs[1][0], np_outputs[2][0]
            if cls.intrinsics.bbox_normalization:
                boxes = boxes / input_h
            if cls.intrinsics.bbox_order == "xy":
                boxes = boxes[:, [1, 0, 3, 2]]
            boxes = np.array_split(boxes, 4, axis=1)
            boxes = list(zip(*boxes))

        # ---ここから改良：信用度とサイズ（面積）の両方を考慮するロジック ---
        best_box = None
        max_area = 0  # 一番大きい面積を記憶する変数

        for box, score in zip(boxes, scores):
            # 【第1フィルター】まずは信用度がしきい値を超えているか
            if score > CONF_THRESHOLD:
                # この時点のboxはまだ生の比率、あるいはNanodetのスケール済み座標
                # 大まかな面積（横幅 × 高さ）を計算する
                # ※標準モデルとNanodetでboxの構造が変わるため、どの形式でも面積を出せるように計算
                w = abs(box[2] - box[0])
                h = abs(box[3] - box[1])
                area = w * h

                # 【第2フィルター】これまで見つかった中で一番面積が大きいか
                if area > max_area:
                    max_area = area
                    best_box = box

        # ループが全部終わった後、合格者の中で「最も面積が大きかったターゲット」を1つだけ変換して返す
        if best_box is not None:
            raw_coords = [float(b) for b in best_box]
            pixel_box = cls.imx500.convert_inference_coords(raw_coords, metadata, cls.cam)
            center =(pixel_box[0] + pixel_box[2] / 2) - 320
            angle = center * 0.103125
            
            return {
                    "x":pixel_box[0],
                    "y":pixel_box[1],
                    "w":pixel_box[2],
                    "h":pixel_box[3],
                    "angle":angle,
                    "center":center
                }

        return None
    """
        
    @classmethod
    def get_targets(cls):
        metadata = cls.cam.capture_metadata()
        np_outputs = cls.imx500.get_outputs(metadata, add_batch=True)


        if np_outputs is None:
            return []

        input_w, input_h = cls.imx500.get_input_size()


        # Nanodet対応
        if cls.intrinsics.postprocess == "nanodet":
            res = postprocess_nanodet_detection(
                outputs=np_outputs[0],
                conf=CONF_THRESHOLD,
                iou_thres=IOU_THRESHOLD,
                max_out_dets=10
            )[0]

            boxes, scores, classes = res
            boxes = scale_boxes(boxes, 1, 1, input_h, input_w, False, False)

            

        else:
            boxes, scores, classes = np_outputs[0][0], np_outputs[1][0], np_outputs[2][0]

            if cls.intrinsics.bbox_normalization:
                boxes = boxes / input_h

            if cls.intrinsics.bbox_order == "xy":
                boxes = boxes[:, [1, 0, 3, 2]]

            boxes = np.array_split(boxes, 4, axis=1)
            boxes = list(zip(*boxes))

        targets = []


        for box, score in zip(boxes, scores):


            if score < CONF_THRESHOLD:
                continue

            raw_coords = [float(b) for b in box]

            pixel_box = cls.imx500.convert_inference_coords(
                raw_coords,
                metadata,
                cls.cam
            )

            center = (pixel_box[0] + pixel_box[2] / 2) - 320
            angle = center * 0.103125

            targets.append({
                "x": pixel_box[0],
                "y": pixel_box[1],
                "w": pixel_box[2],
                "h": pixel_box[3],
                "center": center,
                "angle": angle,
                "score": float(score),
                "size": pixel_box[2] * pixel_box[3]
            })

        return targets
        
    @classmethod
    def get_target(cls):
        targets = cls.get_targets()

        if len(targets) == 0:
            return None

        return max(targets, key=lambda t: t["size"])

    @classmethod
    def startCam(cls):
        cls.cam.start(cls.config, show_preview=False)  # 本番用なのでプレビューはFalse

    @classmethod
    def stopCam(cls):
        cls.cam.stop()

if __name__ == "__main__":
    print("init start")
    AIcam.init()
    print("camera start")
    AIcam.startCam()
    
    try:
        while True:
            targets = AIcam.get_targets()
            if targets is None:
                print("No targets")
                time.sleep(1)
                continue
            print(f"\n===== {len(targets)} targets detected =====")
            print(targets)
            time.sleep(1)
    except KeyboardInterrupt:
        AIcam.stopCam()
