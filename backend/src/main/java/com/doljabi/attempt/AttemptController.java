package com.doljabi.attempt;

import com.doljabi.auth.AuthUser;
import com.doljabi.auth.OnboardingRequired;
import com.doljabi.common.ApiResponse;
import com.doljabi.common.Times;
import jakarta.validation.Valid;
import jakarta.validation.constraints.NotNull;
import lombok.RequiredArgsConstructor;
import org.springframework.http.HttpStatus;
import org.springframework.http.ResponseEntity;
import org.springframework.security.core.annotation.AuthenticationPrincipal;
import org.springframework.web.bind.annotation.PostMapping;
import org.springframework.web.bind.annotation.RequestBody;
import org.springframework.web.bind.annotation.RequestMapping;
import org.springframework.web.bind.annotation.RestController;

import java.math.BigDecimal;
import java.time.Instant;
import java.time.OffsetDateTime;

@RestController
@RequestMapping("/api/v1/attempts")
@RequiredArgsConstructor
@OnboardingRequired
public class AttemptController {

	private final AttemptService attemptService;
	private final VideoStorage videoStorage;

	public record VideoMeta(String contentType, Long sizeBytes) {
	}

	public record CreateRequest(Long gymId, Long colorGradeId, Long problemId, AttemptMode mode, AttemptSource source,
			AttemptResult result, OffsetDateTime recordedAt, BigDecimal durationSec, BigDecimal toppedAtSec,
			BigDecimal markerAtSec, MarkerSource markerSource, @NotNull VideoMeta video) {
	}

	public record VideoUpload(Long videoId, VideoStatus status, String uploadUrl, String s3Key,
			OffsetDateTime uploadExpiresAt) {
	}

	public record CreateResponse(Long attemptId, AttemptResult result, boolean countsForLeaderboard, VideoUpload video) {
	}

	/** 501. 시도 기록 저장 (201). 영상 업로드 URL 은 커밋 뒤 발급하고, 실패하면 null 로 준다. */
	@PostMapping
	public ResponseEntity<ApiResponse<CreateResponse>> create(@AuthenticationPrincipal AuthUser auth,
			@Valid @RequestBody CreateRequest req) {
		AttemptService.Created created = attemptService.create(auth.userId(), new AttemptService.Input(
				req.gymId(), req.colorGradeId(), req.problemId(), req.mode(), req.source(), req.result(),
				req.recordedAt() == null ? null : req.recordedAt().toInstant(), req.durationSec(),
				req.toppedAtSec(), req.markerAtSec(), req.markerSource(),
				req.video().contentType(), req.video().sizeBytes()));
		Attempt a = created.attempt();
		Video v = created.video();
		String uploadUrl = videoStorage.presignPut(v.getS3Key(), v.getContentType()).orElse(null);
		OffsetDateTime expiresAt = uploadUrl == null ? null : Times.kst(Instant.now().plus(VideoStorage.UPLOAD_URL_TTL));
		return ResponseEntity.status(HttpStatus.CREATED).body(ApiResponse.created("시도가 기록되었습니다.",
				new CreateResponse(a.getId(), a.getResult(), a.countsForLeaderboard(),
						new VideoUpload(v.getId(), v.getStatus(), uploadUrl, v.getS3Key(), expiresAt))));
	}
}
