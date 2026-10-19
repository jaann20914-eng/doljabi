package com.doljabi.attempt;

import org.springframework.beans.factory.annotation.Value;
import org.springframework.stereotype.Component;

import java.time.Duration;
import java.util.List;
import java.util.Optional;

/**
 * 영상 저장소(S3) 접근. 교보재 승인 전이라 아직 연결되지 않았다.
 * ponytail: S3 연동(-85) 때 이 클래스 본문만 AWS SDK 호출로 바꾼다. 호출하는 쪽은 "없을 수 있다"(Optional)로 이미 처리한다.
 *
 * stub 모드 (doljabi.storage.stub=true, local 프로필): S3 없이 앱 흐름을 끝까지 테스트하기 위한 가짜 저장소.
 * URL 은 가짜 주소를 주고, 객체는 항상 "있다"(크기 모름)고 답한다.
 */
@Component
public class VideoStorage {

	public static final Duration UPLOAD_URL_TTL = Duration.ofMinutes(30);
	/** stub 모드에서 objectSize 가 돌려주는 값. "객체는 있으나 크기는 모름" */
	public static final long SIZE_UNKNOWN = -1L;

	private final boolean stub;

	public VideoStorage(@Value("${doljabi.storage.stub:false}") boolean stub) {
		this.stub = stub;
	}

	/** Presigned PUT URL. 발급할 수 없으면 empty (시도 저장 API 는 그래도 201, uploadUrl = null). */
	public Optional<String> presignPut(String s3Key, String contentType) {
		return stub ? Optional.of("https://stub.invalid/" + s3Key) : Optional.empty();
	}

	/** 객체 크기(byte). 객체가 없으면 empty. stub 모드는 SIZE_UNKNOWN. */
	public Optional<Long> objectSize(String s3Key) {
		return stub ? Optional.of(SIZE_UNKNOWN) : Optional.empty();
	}

	/** 저장소에 접근 가능한지. false 면 STORAGE_UNAVAILABLE 로 응답한다. */
	public boolean isAvailable() {
		return stub;
	}

	/**
	 * 객체 삭제 (탈퇴 30일 경과). 실패하면 예외를 던져 호출자가 다음 실행으로 미룬다.
	 * S3 연동 전에는 올라간 객체가 없으므로 아무것도 안 한다.
	 */
	public void deleteObjects(List<String> s3Keys) {
		// S3 연동(-85) 때 DeleteObjects 호출로 교체
	}
}
