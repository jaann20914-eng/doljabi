package com.doljabi.attempt;

import org.springframework.stereotype.Component;

import java.time.Duration;
import java.util.Optional;

/**
 * 영상 저장소(S3) 접근. 교보재 승인 전이라 아직 연결되지 않았다.
 * ponytail: S3 연동(-85) 때 이 클래스 본문만 AWS SDK 호출로 바꾼다. 호출하는 쪽은 "없을 수 있다"(Optional)로 이미 처리한다.
 */
@Component
public class VideoStorage {

	public static final Duration UPLOAD_URL_TTL = Duration.ofMinutes(30);

	/** Presigned PUT URL. 발급할 수 없으면 empty (시도 저장 API 는 그래도 201, uploadUrl = null). */
	public Optional<String> presignPut(String s3Key, String contentType) {
		return Optional.empty();
	}

	/** 객체 크기(byte). 객체가 없으면 empty. */
	public Optional<Long> objectSize(String s3Key) {
		return Optional.empty();
	}

	/** 저장소에 접근 가능한지. false 면 STORAGE_UNAVAILABLE 로 응답한다. */
	public boolean isAvailable() {
		return false;
	}
}
