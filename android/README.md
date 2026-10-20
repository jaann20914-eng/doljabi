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

## 커밋 전 검사

Jira 키트를 설치했으면 `android/` 를 바꾼 커밋 전에 `scripts/commit-gate.sh` 가 자동으로 돌고, 실패하면 커밋이 막혀요.
코드 모양에서 실패하면 `./gradlew spotlessApply` 를 돌린 뒤 다시 커밋해요.

## 아직 안 한 것

- 서명 설정 (공용 debug 키, release 키): S15P31A203-109
- dev/prod 서버 주소, debug 빌드에서만 HTTP 허용: S15P31A203-110
- 화면 이동 (Navigation): S15P31A203-111
- Jenkins APK 자동 빌드 (`android/Jenkinsfile`): 인프라
