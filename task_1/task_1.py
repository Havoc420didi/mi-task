import time
import cv2
import sys
import os

# 添加父目录到路径，以便能够导入utils
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from base_move.move_base_hori_line import align_to_horizontal_line, move_to_hori_line

observe = True

def run_task_1(ctrl, msg):
    print('Running task 1...')

    # v2
    move_to_hori_line(ctrl, msg, observe=observe)





