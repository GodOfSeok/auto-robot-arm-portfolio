# 💻 PC 도구 — 내 컴퓨터(윈도우)에서 로봇 web_ui 쓰기

팀원 누구나 자기 노트북에서 GitHub 로 최신 코드를 받아 **web_ui(브라우저 조종판)** 를 켤 수 있게 모아 둔 것.

> 실행 위치: 💻 내 노트북 · 🖥️ 파이 `pi@robot:~ $` · 🐳 컨테이너 `❯` · 🌐 크롬
> 파이: **192.0.2.10** (계정 `pi`, 와이파이 **`ROBOT_WIFI`** — 노트북도 같은 와이파이)
> 비밀번호는 여기 적지 않음 → 팀에서 직접 물어보기

| 파일 (더블클릭) | 하는 일 |
|---|---|
| `pi_address.txt` | **파이 주소** (도구들이 모두 여기서 읽음) — 파이 주소가 바뀌면 **이 파일 한 줄만** 고치기 |
| `setup_button_start.cmd` | 버튼 수신기 상시 대기를 설치·갱신. 종료·백업·코드와 웹 전송·빌드까지 이 파일 하나로 처리. 사용 순서·해제는 [버튼 안내](../self_driving/BUTTON_START.md) 참고 |
| `send_web_ui.cmd` | web_ui 를 파이로 보내고 **새 파일로 다시 켜기** (주행 · 촬영 중이면 안 끊음). 파이의 사진 · 기록은 안 건드림 |
| `start_web_ui.cmd` | web_ui 가 꺼져 있으면 켜고, **켜져 있으면 그대로** → 크롬 열기. 창을 닫아도 web_ui 는 계속 돔 |
| `stop_web_ui.cmd` | web_ui 끄기 (실행 중인 주행 · 촬영도 꺼짐) |
| `send_to_robot.cmd` | self_driving 코드를 파이로 보내고 **빌드까지**. 옛 코드는 `~/ros2_ws_backup/` 에 남김. **best.pt 를 이 파일 위로 끌어다 놓으면** 모델도 같이. 우리 판 YOLO(`mobile_robot/yolov5_ros2_patch/yolo_detect.py`, 입력 416 · 최신 사진)도 같이 보냄 (강사님 원본은 `~/ros2_ws_backup/yolo_detect_orig.py`) |
| `pi_web_ui.sh` | 위 파일들이 파이에 보내서 실행하는 도우미 (직접 안 씀) |

`setup_button_start.cmd`는 `common/car_lights/lights`도 전송하고 빵판 LED 서버를 설치한다.
웹·버튼·팔과 함께 주행 시 빵판 LED와 보드 RGB 모두 자동 실행된다.
`send_to_robot.cmd`도 불빛 파일은 전송하지만, 서버 설치/재시작은 하지 않는다.
처음 연결하거나 서버 파일을 바꿨다면 `setup_button_start.cmd`를 쓴다.
실행 전에 예전 사본으로 손으로 켠 불빛 노드와 `state_keys.py`를 종료한다.

---

## 1. 처음 한 번만 (내 컴퓨터 준비)

**① Git 설치** — https://git-scm.com/download/win → 기본값으로 설치 (Git Bash 같이 설치됨)

**② 저장소 받기**
💻 PowerShell:
```bash
cd $HOME\Desktop
```
```bash
git clone https://github.com/GodOfSeok/auto-robot-arm-portfolio.git
```
- 로그인 창이 뜨면 GitHub 계정으로 로그인 (브라우저 로그인)
- → 바탕화면에 `auto-robot-arm` 폴더가 생김. 도구는 `auto-robot-arm\mobile_robot\pc_tools\`

**③ 파이 접속 확인** — 💻 PowerShell:
```bash
ssh pi@192.0.2.10
```
- 처음엔 `Are you sure you want to continue connecting (yes/no)?` → **`yes`** 입력
- 비밀번호 입력 → `pi@robot:~ $` 가 보이면 OK → `exit` 로 나오기

---

## 2. 쓸 때마다

**① 최신 코드 받기** — 💻 PowerShell:
```bash
cd $HOME\Desktop\auto-robot-arm
```
```bash
git switch main
```
```bash
git pull
```
- `Already up to date.` 또는 바뀐 파일 목록이 나오면 OK
- ⚠ `error: Your local changes ... would be overwritten` → 내가 고친 파일이 있다는 뜻. 고친 게 필요 없으면 `git stash` 후 다시 `git pull`, 필요하면 팀에 물어보기

**② 파이로 보내기** — `mobile_robot\pc_tools\send_web_ui.cmd` 더블클릭 → 파이 비밀번호 (SSH 키를 등록했으면 안 물어봄) → web_ui 가 새 파일로 다시 켜짐
- self_driving 코드도 바뀌었으면 `send_to_robot.cmd` 도 → 보내고 빌드까지 자동

**③ 켜기** — `start_web_ui.cmd` 더블클릭 → 켜지면 크롬이 바로 열림
- 다른 사람이 이미 켰으면 다시 켜지 않고 그 화면을 같이 씀 (예전처럼 남의 web_ui 를 죽이지 않음)
- 까만 창은 닫아도 됨. 끌 때는 `stop_web_ui.cmd`
- 크롬 주소: **http://192.0.2.10:5000** (즐겨찾기 ⭐)

**④ 조종판에서**
- 모드 🚗 자율주행 · 모델 고르기 · **버전** 칸에 이번 시험 이름 (예: `v2모델 주차수정`) → **▶ 실행**
- 끝나면 **■ 정지** (급하면 **⛔ 긴급정지** / 스페이스바)
- 🏁 **주행 기록** 칸에 `날짜_시각_버전` 으로 자동 저장 → 📋 요약 · ⬇ zip
- 문제가 생기면 📍 **사건 기록** (지도에서 위치 누르고 M) → 자세한 건 `mobile_robot/web_ui/README.md`

---

## ⚠ 주의
- web_ui 는 파이에 **하나만** 뜸. 여러 명이 `start_web_ui.cmd` 를 눌러도 같은 화면을 같이 봄
- 예전 `~/.stop_ros.sh` 는 이름에 ros 가 들어간 것을 다 끄므로 web_ui(`ros2_ws/web_ui`) 도 같이 꺼졌음 → 도구들은 web_ui 를 빼고 끈다
- 같은 와이파이의 누구나 조종판을 열 수 있음 (수업용). 차가 움직이는 동안 다른 사람 화면에서 ▶ 실행을 누르지 않기
- 파이의 web_ui 폴더는 **마지막에 보낸 사람 것**으로 덮어씀 → 보내기 전에 꼭 `git pull` 로 최신 받기

## 🆘 막히면
| 보이는 것 | 할 일 |
|---|---|
| `git` 을 찾을 수 없음 | Git 설치 후 PowerShell 새로 열기 |
| `Repository not found` (clone/pull) | 저장소에 초대 안 됨 → GitHub 초대 수락 |
| `ssh: connect ... timed out` | ① 노트북이 `ROBOT_WIFI` 와이파이인지 ② **파이 주소가 바뀌었는지**: 파이 화면(모니터·VNC) 터미널에서 `hostname -I` → 첫 숫자를 `pi_address.txt` 에 적기 (재부팅하면 바뀔 수 있음. 2026-11-10 에 .121 → .45) |
| `Permission denied` | 파이 비밀번호 다시 |
| `Error: No such container: IntelPi` | 🖥️ 파이에서 `docker start IntelPi` |
| `Cannot reach the Pi` | 위 `timed out` 과 같음 (와이파이 · 파이 주소) |
| `web_ui did not start` | 까만 창의 로그 끝부분을 Claude 에게 |
| `자율주행 · 촬영이 실행 중이라 다시 켜지 않음` | 실행 중인 걸 ■ 정지한 뒤 `send_web_ui.cmd` 다시 |
| `ros2: command not found` | 컨테이너 밖에서 실행함 → 🖥️ 파이에서 `./exec_ros.sh` 로 들어가기 |
