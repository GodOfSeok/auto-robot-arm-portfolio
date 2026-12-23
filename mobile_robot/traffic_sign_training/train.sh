#!/bin/bash
# 🖥️ GPU 서버에서 표지판 모델 학습
# 사용법 (서버의 yolov5 폴더에서, 가상환경 켠 상태):
#   bash train.sh <data.yaml 전체 경로> [GPU번호]
#   예) bash train.sh ~/Downloads/traffic_sign/data.yaml 0
set -e

DATA_YAML="${1:?data.yaml 전체 경로를 첫 번째 인자로 주세요}"
GPU="${2:-0}"   # 짝꿍과 다른 번호 쓰기 (nvidia-smi 로 비어 있는 GPU 확인)

if [ ! -f "train.py" ]; then
  echo "yolov5 폴더 안에서 실행하세요 (train.py 가 있는 곳)."
  exit 1
fi

# yolov5s: 로봇 파이가 CPU로 돌리므로 가벼운 모델
# patience 15: 15에폭 동안 나아지지 않으면 자동 종료 (과적합 방지)
CUDA_VISIBLE_DEVICES="${GPU}" python train.py \
  --img 640 \
  --batch 64 \
  --epochs 100 \
  --patience 15 \
  --data "${DATA_YAML}" \
  --weights yolov5s.pt \
  --name traffic_sign

echo
echo "끝! 결과: runs/train/traffic_sign*/weights/best.pt"
echo "가장 최근 폴더: $(ls -td runs/train/traffic_sign* | head -1)"
