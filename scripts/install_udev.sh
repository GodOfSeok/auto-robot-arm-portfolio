#!/bin/bash
# udev 규칙 설치: USB 장치(라이다, 제어 보드, 카메라)에 항상 같은 이름을 붙여 준다.
#   /dev/ldlidar (라이다), /dev/rrc (로봇 제어 보드), /dev/usb_cam (USB 카메라)
# 사용법 (🍓 파이에서, 저장소 폴더 안에서):  ./scripts/install_udev.sh
set -e

# 이 스크립트 위치 기준으로 config/udev 폴더 찾기
RULES_DIR="$(cd "$(dirname "$0")/../config/udev" && pwd)"

if ! ls "${RULES_DIR}"/*.rules >/dev/null 2>&1; then
  echo "config/udev/ 에 .rules 파일이 없습니다. 강사님 제공 파일을 먼저 넣어 주세요."
  exit 1
fi

echo "설치할 규칙:"; ls "${RULES_DIR}"/*.rules

sudo cp "${RULES_DIR}"/*.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "완료! 장치를 뽑았다 다시 꽂은 뒤 확인하세요:"
echo "  ls -l /dev/ldlidar /dev/rrc /dev/usb_cam"
