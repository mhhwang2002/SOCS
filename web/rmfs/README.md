# SOCS RMFS 웹 데모

저장소 루트에서 Python 3.13 이상으로 실행합니다.

```powershell
$env:PYTHONPATH = 'src'
python -m web.rmfs.server
```

브라우저에서 `http://127.0.0.1:8080`을 엽니다. 휴대폰으로 같은 Wi-Fi에서 테스트하려면 `HOST`를 `0.0.0.0`으로 설정하고 노트북의 사설 IP 주소에 접속합니다. 애니메이션은 WebGL과 Three.js CDN 연결을 사용합니다.

## Google Cloud Run

결제가 활성화된 Google Cloud 프로젝트를 선택하고, 아래 명령을 저장소 루트에서 실행합니다. `PROJECT_ID`를 실제 프로젝트 ID로 바꿉니다. 소스 업로드는 `.gcloudignore`, 컨테이너 빌드는 `.dockerignore`의 파일 범위를 사용합니다.

```powershell
gcloud run deploy socs-rmfs --project PROJECT_ID --source . --region us-central1 --allow-unauthenticated --cpu 1 --memory 512Mi --min-instances 0 --max-instances 1 --concurrency 8 --timeout 1800s
```

웹 요청과 화면 파일은 함께 처리하고, 인스턴스당 시뮬레이션은 한 건씩 실행합니다. 로봇은 최대 30대, 주문은 최대 100건이며 모델 계산에 25분 제한을 둡니다. 사용자가 연결을 종료하면 서버가 다음 스트림 쓰기에서 연결 종료를 감지할 때 중단됩니다. 실행 결과는 현재 브라우저 세션에서 확인할 수 있습니다.

DEVSph 화살표는 엔진에서 실행된 전이 기록을 사용합니다. 3D 이동은 시뮬레이션 시간 0.25초 간격으로 얻은 자세를 보간합니다.

누적 에너지는 E2 입력값을 사용한 추정치입니다. 실제 실행된 직선 주행의 구동 에너지와 전체 시뮬레이션 동안 로봇마다 40 W의 보조 전력을 포함합니다. 회전 및 랙 승강의 별도 구동 에너지는 포함되지 않습니다.

## 정적 재생 페이지

아래 명령은 30대·100건·시드 0의 완주 기록과 브라우저 자산을 출력 디렉터리에 저장합니다. 실행이 끝난 뒤 출력 디렉터리를 정적 파일 서버에서 열면 됩니다.

```powershell
$env:PYTHONPATH = 'src'
python -m web.rmfs.build_replay tmp/rmfs-render
python -m http.server 8081 --directory tmp/rmfs-render
```

Render는 `codex/rmfs-render` 브랜치의 루트에서 정적 파일을 게시합니다. 로봇 수와 주문 수를 바꿔 계산하는 웹 앱은 정적 재생 페이지의 **Configure a simulation** 링크에서 열 수 있습니다.
