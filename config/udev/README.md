# config/udev/ — USB 장치 이름 규칙

USB 장치를 어느 포트에 꽂아도 **항상 같은 이름**으로 찾을 수 있게 해 주는 규칙입니다.
파이에서 `./scripts/install_udev.sh`를 실행하면 설치됩니다.

| 파일 | 장치 | 생기는 이름 |
|---|---|---|
| `ldlidar.rules` | 라이다 | `/dev/ldlidar` |
| `angstrong-camera.rules` | 깊이(3D) 카메라 | 권한만 열어 줌 |
| `99-ttyACM0.rules` | 로봇 제어 보드 | `/dev/rrc` |
| `99-usb-cam.rules` | USB 카메라 | `/dev/usb_cam` |

✅ 강사님 원본의 오타 2개를 **고친 버전**입니다.
- `99-ttyACM0.rules`: `SYMLINK+="rrc"ATTRS` → `SYMLINK+="rrc", ATTRS` (쉼표 누락)
- `99-usb-cam.rules`: `ATTRS{{idVendor}` → `ATTRS{idVendor}` (중괄호 하나 더)

⚠️ 오타가 있는 원본이 설치된 파이는 `/dev/rrc`, `/dev/usb_cam`이 안 생길 수 있습니다.
`ls -l /dev/rrc /dev/usb_cam`으로 확인하고, 없으면 이 폴더의 규칙으로 다시 설치합니다.
