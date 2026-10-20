# android

돌잡이 안드로이드 앱 (Kotlin, Jetpack Compose)

- 담당: 박지원, 정유진, 윤주하 (루트 `CLAUDE.md` §1)
- 쓸 라이브러리: CameraX, LiteRT(TFLite), MediaPipe, Media3, Retrofit, Room, WorkManager (필요할 때 추가)
- 브랜치: 작업 브랜치 → `android/dev` (개발 통합) → `android/jenkins` (Jenkins 연결 후, 머지하면 APK 빌드)

## 기본값 (S15P31A203-108, 10/20)

| 항목 | 값 |
| --- | --- |
| applicationId · namespace | `com.doljabi.app`. 바꾸지 않아요. Google 로그인(Android OAuth 클라이언트)과 Play 가 이 이름에 묶여요 |
| minSdk | 35 (Android 15, 요구사항 NFR-07). Android 15 미만 폰에는 설치되지 않아요 |
| compileSdk · targetSdk | 37 |
| 빌드 도구 | AGP 9.4.1, Gradle 9.6.0 (Android Studio Rabbit 1 템플릿 그대로) |
| JDK | Gradle 이 JDK 25 로 돌아요 (`gradle/gradle-daemon-jvm.properties`). Android Studio 에 들어 있는 JDK 가 25 예요 |
| DI | Hilt. `DoljabiApplication`, `MainActivity` 에 이미 붙어 있어요 |
| 코드 모양 | ktlint 1.8.0 (Spotless 로 실행). 규칙은 `.editorconfig` (android_studio 스타일) |

Android Studio 는 **Rabbit 1 (2026.2.1) 이상**을 써요. 더 낮으면 AGP 9.4 프로젝트를 못 열 수 있어요.

## 처음 열기

1. Android Studio Rabbit 1 이상을 설치해요 (Standard 설치, SDK 라이선스 동의).
2. Android Studio → Open → 레포의 **`android/` 폴더**를 열어요 (레포 루트가 아님).
3. Gradle sync 가 끝나면 Run ▶ 으로 Android 15 이상 폰이나 에뮬레이터에 설치해요.

`local.properties`(이 PC 의 SDK 경로)는 Android Studio 가 만들어요. 커밋하지 않아요.

## 명령 (`android/` 에서)

```bash
./gradlew assembleDebug        # 디버그 APK → app/build/outputs/apk/debug/
./gradlew test                 # 단위 테스트
./gradlew lint                 # Android Lint
./gradlew spotlessApply        # ktlint 로 코드 모양 자동 정리 (커밋 전에)
./gradlew spotlessCheck        # 정리 안 된 파일이 있으면 실패
bash scripts/commit-gate.sh    # 위 검사를 한 번에 (커밋 전 자동 실행)
```

Windows cmd·PowerShell 에서는 `gradlew.bat` 을 써요.

## 폴더 구조 (기능별 · 모듈 하나)

```text
app/src/main/java/com/doljabi/app/
├─ DoljabiApplication.kt   Hilt 시작점
├─ MainActivity.kt         화면을 띄우는 곳
├─ core/                   여러 화면이 같이 쓰는 것
│  └─ designsystem/theme/  색·글꼴·테마 (디자인 시스템 S15P31A203-82·86 에서 채움)
└─ feature/                기능별 화면
   └─ home/HomeScreen.kt   자리 표시용 (S15P31A203-87·111 에서 바뀜)
```

- 새 화면은 `feature/<기능>/` 아래에 `XxxScreen.kt` 와 `XxxViewModel.kt` 를 같이 둬요.
- 여러 기능이 같이 쓰는 코드(서버 연결, 공통 컴포넌트)는 `core/` 아래에 둬요.
- ViewModel 은 `@HiltViewModel class XxxViewModel @Inject constructor(...)` 로 만들어요.

## 서명 (S15P31A203-109)

`android/local.properties` 에 아래 값을 넣어요. 이 파일은 커밋되지 않고, Jenkins 는 같은 이름의 환경변수를 읽어요 (`infra/SECRETS.md` §3).
경로는 `/` 로 써요 (`\` 를 쓰면 `\\` 로 두 번 써야 해요).

```properties
# 팀 공용 debug 키 (필수). Google 로그인은 이 키로 서명한 앱만 돼요
DEBUG_KEYSTORE_PATH=C:/doljabi-keys/doljabi-debug.jks

# release 키 (선택). 로컬에서 서명된 release APK·AAB 를 만들 때만
KEYSTORE_PATH=
KEYSTORE_PASSWORD=
KEY_ALIAS=
KEY_PASSWORD=
```

- `DEBUG_KEYSTORE_PATH` 가 없으면 빌드할 때 경고가 뜨고 그 PC 기본 debug 키로 서명돼요. 앱은 돌지만 Google 로그인이 안 돼요.
- 공용 debug 키의 별칭·비밀번호는 안드로이드 기본값(`androiddebugkey` / `android`)이라 경로만 넣어요.
- `KEYSTORE_PATH` 가 없으면 release 빌드는 서명 없이 나와요.
- 확인: `./gradlew signingReport` 의 debug SHA1 이 공용 debug 키 지문(인프라 세팅 가이드 0-4 표)과 같으면 돼요.
- 다른 키로 서명된 앱이 폰에 깔려 있으면 서명이 달라서 한 번 지우고 다시 깔아야 해요.

## 커밋 전 검사

Jira 키트를 설치했으면 `android/` 를 바꾼 커밋 전에 `scripts/commit-gate.sh` 가 자동으로 돌고, 실패하면 커밋이 막혀요.
코드 모양에서 실패하면 `./gradlew spotlessApply` 를 돌린 뒤 다시 커밋해요.

## 아직 안 한 것

- dev/prod 서버 주소, debug 빌드에서만 HTTP 허용: S15P31A203-110
- 화면 이동 (Navigation): S15P31A203-111
- Jenkins APK 자동 빌드 (`android/Jenkinsfile`): 인프라
