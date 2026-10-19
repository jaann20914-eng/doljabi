# backend — 돌잡이 메인 서버

Java 21 · Spring Boot 4.1.1 · PostgreSQL 16 · Redis 8 · Gradle 9.8 (wrapper)
담당 윤주하. 브랜치 `backend/<type>/S15P31A203-N-desc` → `backend/dev` → `backend/jenkins`(배포).

## 실행하기

### 준비 (한 번만)

1. **Docker Desktop** 설치 (관리자 권한 필요). DB·Redis 를 컨테이너로 띄운다.
2. JDK 는 따로 안 깔아도 된다. Gradle 이 컴파일용 JDK 21 을 `~/.gradle/jdks` 에 자동으로 받는다.
   Gradle 자체를 실행할 Java 는 필요한데, Android Studio 가 깔려 있으면 그 안의 JDK 를 쓰면 된다:
   ```bash
   export JAVA_HOME="/c/Program Files/Android/Android Studio/jbr"   # Git Bash 기준
   ```

### 매번

```bash
# 1) DB·Redis 켜기 (레포 루트에서)
cd infra/local && cp -n .env.example .env && docker compose up -d && cd ../..

# 2) 서버 켜기
cd backend && ./gradlew bootRun
```

- 헬스체크: http://localhost:8080/api/actuator/health → `{"status":"UP"}`
- 테스트·빌드: `./gradlew test` · `./gradlew build`

설정값은 `src/main/resources/application.yml` 에서 환경변수로 읽는다 (`POSTGRES_*`, `REDIS_*`, `GOOGLE_WEB_CLIENT_ID`, `AI_SERVER_URL`). 이름은 `infra/SECRETS.md` 와 같다. 로컬 기본값이 들어 있어서 아무것도 안 넣어도 `infra/local` 의 DB 에 붙는다.

## 폴더 구조

```
build.gradle / settings.gradle   의존성·JDK 설정
src/main/java/com/doljabi/
├── DoljabiApplication.java      시작점
└── config/DoljabiProperties     application.yml 의 doljabi.* (jwt, google, gym, ai)
src/main/resources/application.yml
scripts/commit-gate.sh           커밋 전 자동 실행 (./gradlew test)
```

기능이 추가될 때마다 이 표를 늘린다.
