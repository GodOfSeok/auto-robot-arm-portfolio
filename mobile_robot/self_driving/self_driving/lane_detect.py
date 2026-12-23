#!/usr/bin/env python3
# encoding: utf-8
# @data:2023/03/11
# @author:aiden
# lane detection for autonomous driving
import os
import cv2
import math
import queue
import threading
import numpy as np
import sdk.common as common
from cv_bridge import CvBridge

bridge = CvBridge()

lab_data = common.get_yaml_data("/home/ubuntu/software/lab_tool/lab_config.yaml")

class LaneDetector(object):
    def __init__(self, color, pick='largest', strict_b=0, board_exclude=False):
        # lane color
        self.target_color = color
        # [우리 팀] 노란선만 고르기 (2026-11-10: 로봇팔 받침대 나무 판자·표지판 테두리를 노란선으로 고름)
        #   lab_config.yaml 노란색 기준(B>=132)은 넓어서 베이지색 판자(B 약 147)도 통과함. 진짜 노란선은 B 약 172.
        #   strict_b > 0 : 띠마다 먼저 B>=strict_b(엄격)로 찾고, 못 찾은 띠만 원래 기준으로 다시 찾음
        #                  (조명에 바랜 노란선은 B 가 낮아서 엄격 기준만 쓰면 선을 잃음)
        #   board_exclude: "판자색 + 속이 꽉 찬 네모 덩어리"를 판자로 보고 노란선 후보에서 뺌
        #   0 / False 면 원본과 똑같이 동작
        self.strict_b = int(strict_b)
        self.board_exclude = bool(board_exclude)
        self._loose = None          # 엄격 기준이 못 찾은 띠에서 쓸 원래 기준 영상
        self.last_board = None      # 판자로 본 곳 (화면 표시용)
        self.last_source = ''       # 띠마다 어느 기준으로 찾았는지: S=엄격, L=원래, -=못 찾음
        # [우리 팀] 띠(ROI)마다 노란 덩어리를 고르는 방식
        #   'largest'  : 가장 큰 덩어리 (원본)
        #   'leftmost' : 가장 왼쪽 덩어리 = 바깥 테두리 (섬 테두리로 갈아타기 방지)
        self.pick = pick
        self.last_centers = [-1, -1, -1]  # [가까운 띠, 중간 띠, 먼 띠]의 노란선 x (못 찾으면 -1)
        self.last_candidates = []  # ⑤에서는 가장 왼쪽 대신 이전 선에 가까운 후보를 선택
        # ROI for lane detection
        if os.environ['DEPTH_CAMERA_TYPE'] == 'ascamera':
            self.rois = ((338, 360, 0, 320, 0.7), (292, 315, 0, 320, 0.2), (248, 270, 0, 320, 0.1))
        else:
            self.rois = ((450, 480, 0, 320, 0.7), (390, 480, 0, 320, 0.2), (330, 480, 0, 320, 0.1))
        self.weight_sum = 1.0

    def set_roi(self, roi):
        self.rois = roi

    @staticmethod
    def get_area_max_contour(contours, threshold=100):
        '''
        obtain the contour corresponding to the maximum area
        :param contours:
        :param threshold:
        :return:
        '''
        contour_area = zip(contours, tuple(map(lambda c: math.fabs(cv2.contourArea(c)), contours)))
        contour_area = tuple(filter(lambda c_a: c_a[1] > threshold, contour_area))
        if len(contour_area) > 0:
            max_c_a = max(contour_area, key=lambda c_a: c_a[1])
            return max_c_a
        return None
    
    @staticmethod
    def get_leftmost_contour(contours, threshold=100):
        '''
        [우리 팀] 면적이 threshold 보다 큰 덩어리 중 가장 왼쪽(x가 가장 작은) 것
        반환 형식은 get_area_max_contour 와 같음: (contour, area) 또는 None
        '''
        candidates = []
        for c in contours:
            area = math.fabs(cv2.contourArea(c))
            if area > threshold:
                x, _, w, _ = cv2.boundingRect(c)
                candidates.append((x + w / 2.0, c, area))
        if not candidates:
            return None
        _, c, area = min(candidates, key=lambda t: t[0])
        return c, area

    def add_horizontal_line(self, image):
        #   |____  --->   |————   ---> ——
        h, w = image.shape[:2]
        roi_w_min = int(w/2)
        roi_w_max = w
        roi_h_min = 0
        roi_h_max = h
        roi = image[roi_h_min:roi_h_max, roi_w_min:roi_w_max]  # crop the right half
        flip_binary = cv2.flip(roi, 0)  # flip upside down
        max_y = cv2.minMaxLoc(flip_binary)[-1][1]  # extract the coordinates of the top-left point with a value of 255

        return h - max_y

    def add_vertical_line_far(self, image):
        h, w = image.shape[:2]
        roi_w_min = int(w/8)
        roi_w_max = int(w/2)
        roi_h_min = 0
        roi_h_max = h
        roi = image[roi_h_min:roi_h_max, roi_w_min:roi_w_max]
        flip_binary = cv2.flip(roi, -1)  # flip the image horizontally and vertically
        #cv2.imshow('1', flip_binary)
        # min_val, max_val, min_loc, max_loc = cv2.minMaxLoc(ret)
        # minVal：the minimum value
        # maxVal：the maximum value
        # minLoc：the location of the minimum value
        # maxLoc：the location of the maximum value
        # the order of traversal is: first rows, then columns, with rows from left to right and columns from top to bottom
        (x_0, y_0) = cv2.minMaxLoc(flip_binary)[-1]  # extract the coordinates of the top-left point with a value of 255
        y_center = y_0 + 55
        roi = flip_binary[y_center:, :]
        (x_1, y_1) = cv2.minMaxLoc(roi)[-1]
        down_p = (roi_w_max - x_1, roi_h_max - (y_1 + y_center))
        
        y_center = y_0 + 65
        roi = flip_binary[y_center:, :]
        (x_2, y_2) = cv2.minMaxLoc(roi)[-1]
        up_p = (roi_w_max - x_2, roi_h_max - (y_2 + y_center))

        up_point = (0, 0)
        down_point = (0, 0)
        if up_p[1] - down_p[1] != 0 and up_p[0] - down_p[0] != 0:
            up_point = (int(-down_p[1]/((up_p[1] - down_p[1])/(up_p[0] - down_p[0])) + down_p[0]), 0)
            down_point = (int((h - down_p[1])/((up_p[1] - down_p[1])/(up_p[0] - down_p[0])) + down_p[0]), h)

        return up_point, down_point

    def add_vertical_line_near(self, image):
        # ——|         |——        |
        #   |   --->  |     --->
        h, w = image.shape[:2]
        roi_w_min = 0
        roi_w_max = int(w/2)
        roi_h_min = int(h/2)
        roi_h_max = h
        roi = image[roi_h_min:roi_h_max, roi_w_min:roi_w_max]
        flip_binary = cv2.flip(roi, -1)  # flip the image horizontally and vertically
        #cv2.imshow('1', flip_binary)
        (x_0, y_0) = cv2.minMaxLoc(flip_binary)[-1]  # extract the coordinates of the top-left point with a value of 255
        down_p = (roi_w_max - x_0, roi_h_max - y_0)

        (x_1, y_1) = cv2.minMaxLoc(roi)[-1]
        y_center = int((roi_h_max - roi_h_min - y_1 + y_0)/2)
        roi = flip_binary[y_center:, :] 
        (x, y) = cv2.minMaxLoc(roi)[-1]
        up_p = (roi_w_max - x, roi_h_max - (y + y_center))

        up_point = (0, 0)
        down_point = (0, 0)
        if up_p[1] - down_p[1] != 0 and up_p[0] - down_p[0] != 0:
            up_point = (int(-down_p[1]/((up_p[1] - down_p[1])/(up_p[0] - down_p[0])) + down_p[0]), 0)
            down_point = down_p

        return up_point, down_point, y_center

    def get_binary(self, image):
        # recognize color through LAB space
        img_lab = cv2.cvtColor(image, cv2.COLOR_RGB2LAB)  # convert RGB to LAB
        img_blur = cv2.GaussianBlur(img_lab, (3, 3), 3)  # Gaussian blur denoising
        mask = cv2.inRange(img_blur, tuple(lab_data['lab']['Stereo'][self.target_color]['min']), tuple(lab_data['lab']['Stereo'][self.target_color]['max']))  # 二值化
        eroded = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))  # erode
        dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))  # dilate

        # [우리 팀] 노란선만 고르기 (strict_b / board_exclude). 꺼져 있으면 원본 그대로 반환
        self._loose = None
        self.last_board = None
        if self.strict_b <= 0 and not self.board_exclude:
            return dilated
        loose = dilated
        if self.board_exclude:
            board = self.find_board(img_blur)
            self.last_board = board
            loose = loose.copy()
            loose[board > 0] = 0
        if self.strict_b <= 0:
            return loose
        lo = lab_data['lab']['Stereo'][self.target_color]['min']
        hi = lab_data['lab']['Stereo'][self.target_color]['max']
        strict = cv2.inRange(img_blur, (lo[0], lo[1], max(lo[2], self.strict_b)), tuple(hi))
        strict = cv2.erode(strict, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        strict = cv2.dilate(strict, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        if self.last_board is not None:
            strict[self.last_board > 0] = 0
        self._loose = loose   # 엄격 기준이 못 찾은 띠에서만 씀 (__call__)
        return strict

    def find_board(self, img_lab):
        """[우리 팀] 나무 판자(로봇팔 받침대 등) 찾기: 노란선보다 덜 노란 밝은 색이
        '속이 꽉 찬 네모 덩어리'로 모인 곳. 비스듬한 노란선은 네모 안이 비어 있어서 걸리지 않음.
        2026-11-10 녹화 영상 239장에서 이걸 빼도 노란선을 잃은 프레임 0장."""
        b_cut = self.strict_b if self.strict_b > 0 else 155
        lo = lab_data['lab']['Stereo'][self.target_color]['min']
        board = cv2.inRange(img_lab, (lo[0], 126, lo[2]), (255, 137, b_cut - 1))
        board = cv2.morphologyEx(board, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
        out = np.zeros_like(board)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(board)
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if w >= 40 and h >= 20 and area >= 0.55 * w * h:
                out[labels == i] = 255
        return cv2.dilate(out, np.ones((9, 9), np.uint8))

    def __call__(self, image, result_image):
        # extract the center point based on the proportion
        centroid_sum = 0
        h, w = image.shape[:2]
        max_center_x = -1
        center_x = []
        source = ''
        self.last_candidates = []
        for roi in self.rois:
            max_contour_area = None
            candidates = []
            # [우리 팀] 엄격 기준(image) → 못 찾으면 원래 기준(self._loose) 순서로 찾음. _loose 가 없으면 원본과 같음
            for k, src in enumerate((image, self._loose)):
                if src is None:
                    continue
                blob = src[roi[0]:roi[1], roi[2]:roi[3]]  # crop ROI
                contours = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_TC89_L1)[-2]  # find contours
                candidates = [float(cv2.minAreaRect(c)[0][0]) + roi[2]
                              for c in contours if abs(cv2.contourArea(c)) > 30]
                if self.pick == 'leftmost':
                    max_contour_area = self.get_leftmost_contour(contours, 30)  # [우리 팀] 가장 왼쪽 덩어리
                else:
                    max_contour_area = self.get_area_max_contour(contours, 30)  # obtain the contour with the largest area
                if max_contour_area is not None:
                    source += 'SL'[k] if self._loose is not None else ''
                    break
            if max_contour_area is None and self._loose is not None:
                source += '-'
            self.last_candidates.append(candidates)
            if max_contour_area is not None:
                rect = cv2.minAreaRect(max_contour_area[0])  # the minimum bounding rectangle
                box = np.intp(cv2.boxPoints(rect))  # four corners
                for j in range(4):
                    box[j, 1] = box[j, 1] + roi[0]
                cv2.drawContours(result_image, [box], -1, (255, 255, 0), 2)  # draw the rectangle composed of the four points

                # obtain the diagonal points of the rectangle
                pt1_x, pt1_y = box[0, 0], box[0, 1]
                pt3_x, pt3_y = box[2, 0], box[2, 1]
                # the center point of the line
                line_center_x, line_center_y = (pt1_x + pt3_x) / 2, (pt1_y + pt3_y) / 2

                cv2.circle(result_image, (int(line_center_x), int(line_center_y)), 5, (0, 0, 255), -1)  # draw the center point
                center_x.append(line_center_x)
            else:
                center_x.append(-1)
        self.last_centers = list(center_x)  # [우리 팀] 띠별 노란선 x 저장 (self_driving 에서 사용)
        self.last_source = source
        for i in range(len(center_x)):
            if center_x[i] != -1:
                if center_x[i] > max_center_x:
                    max_center_x = center_x[i]
                centroid_sum += center_x[i] * self.rois[i][-1]
        if centroid_sum == 0:
            return result_image, None, max_center_x
        center_pos = centroid_sum / self.weight_sum  # calculate the center point based on the proportion
        angle = math.degrees(-math.atan((center_pos - (w / 2.0)) / (h / 2.0)))
        
        return result_image, angle, max_center_x

image_queue = queue.Queue(2)
def image_callback(ros_image):
    cv_image = bridge.imgmsg_to_cv2(ros_image, "bgr8")
    bgr_image = np.array(cv_image, dtype=np.uint8)
    if image_queue.full():
        # if the queue is full, remove the oldest image
        image_queue.get()
        # put the image into the queue
    image_queue.put(bgr_image)

def main():
    running = True
    # self.get_logger().info('\033[1;32m%s\033[0m' % (*tuple(lab_data['lab']['Stereo'][self.target_color]['min']), tuple(lab_data['lab']['Stereo'][self.target_color]['max'])))

    while running:
        try:
            image = image_queue.get(block=True, timeout=1)
        except queue.Empty:
            if not running:
                break
            else:
                continue
        binary_image = lane_detect.get_binary(image)
        cv2.imshow('binary', binary_image)
        img = image.copy()
        y = lane_detect.add_horizontal_line(binary_image)
        roi = [(0, y), (640, y), (640, 0), (0, 0)]
        cv2.fillPoly(binary_image, [np.array(roi)], [0, 0, 0])  # fill the top with black to avoid interference
        min_x = cv2.minMaxLoc(binary_image)[-1][0]
        cv2.line(img, (min_x, y), (640, y), (255, 255, 255), 50)  # draw a virtual line to guide the turning
        result_image, angle, x = lane_detect(binary_image, image.copy()) 
        '''
        up, down = lane_detect.add_vertical_line_far(binary_image)
        #up, down, center = lane_detect.add_vertical_line_near(binary_image)
        cv2.line(img, up, down, (255, 255, 255), 10)
        '''
        cv2.imshow('image', img)
        key = cv2.waitKey(1)
        if key == ord('q') or key == 27:  # press Q or Esc to quit
            break

    cv2.destroyAllWindows()
    rclpy.shutdown()

if __name__ == '__main__':
    import rclpy
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node('lane_detect')
    lane_detect = LaneDetector('yellow')
    node.create_subscription(Image, '/ascamera/camera_publisher/rgb0/image', image_callback, 1)
    threading.Thread(target=main, daemon=True).start()
    rclpy.spin(node)




