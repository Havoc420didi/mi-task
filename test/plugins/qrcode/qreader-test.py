from qreader import QReader
import cv2

# 创建QReader实例
qreader = QReader()

# 读取包含二维码的图像
image = cv2.cvtColor(cv2.imread("captured_images/qrcode-2/image_20250511_103244.png"), cv2.COLOR_BGR2RGB)

# 检测并解码二维码
decoded_text = qreader.detect_and_decode(image=image)

print(decoded_text[0])