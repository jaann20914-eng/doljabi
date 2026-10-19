package com.doljabi.attempt;

import com.doljabi.common.ApiException;
import com.doljabi.common.ErrorCode;
import com.doljabi.common.Times;
import com.doljabi.gym.Gym;
import com.doljabi.gym.GymColorGrade;
import com.doljabi.gym.GymColorGradeRepository;
import com.doljabi.gym.GymRepository;
import com.doljabi.gym.Problem;
import com.doljabi.gym.ProblemRepository;
import lombok.RequiredArgsConstructor;
import org.springframework.stereotype.Service;
import org.springframework.transaction.annotation.Transactional;

import java.math.BigDecimal;
import java.time.Duration;
import java.time.Instant;
import java.time.format.DateTimeFormatter;
import java.util.UUID;

@Service
@RequiredArgsConstructor
@Transactional
public class AttemptService {

	static final BigDecimal UPLOAD_MAX_SEC = BigDecimal.valueOf(180);        // P-18
	static final long VIDEO_MAX_BYTES = 2_147_483_648L;                     // 2GB
	static final Duration RECORDED_AT_FUTURE_TOLERANCE = Duration.ofMinutes(5);
	private static final DateTimeFormatter KEY_DATE = DateTimeFormatter.ofPattern("yyyyMMdd").withZone(Times.KST);

	private final AttemptRepository attemptRepository;
	private final VideoRepository videoRepository;
	private final GymRepository gymRepository;
	private final GymColorGradeRepository colorGradeRepository;
	private final ProblemRepository problemRepository;

	/** 시도 저장 입력. enum 값 오류는 JSON 파싱 단계에서 400 INVALID_REQUEST 가 된다. */
	public record Input(Long gymId, Long colorGradeId, Long problemId, AttemptMode mode, AttemptSource source,
			AttemptResult result, Instant recordedAt, BigDecimal durationSec, BigDecimal toppedAtSec,
			BigDecimal markerAtSec, MarkerSource markerSource, String contentType, Long sizeBytes) {
	}

	public record Created(Attempt attempt, Video video) {
	}

	/** 처리 순서 2~10 (명세 501). URL 발급·캐시 무효화는 커밋 뒤 호출자가 한다. */
	public Created create(Long userId, Input in) {
		validateShape(in);
		validateTiming(in, Instant.now());
		Gym gym = gymRepository.findByIdAndActiveTrue(in.gymId())
				.orElseThrow(() -> new ApiException(ErrorCode.GYM_NOT_FOUND));
		GymColorGrade color = colorGradeRepository.findByIdAndGymId(in.colorGradeId(), gym.getId())
				.orElseThrow(() -> new ApiException(ErrorCode.COLOR_NOT_IN_GYM));
		Problem problem = resolveProblem(in, gym, color);
		if (in.source() == AttemptSource.UPLOAD && in.durationSec().compareTo(UPLOAD_MAX_SEC) > 0) {
			throw new ApiException(ErrorCode.UPLOAD_TOO_LONG);
		}
		if (in.sizeBytes() > VIDEO_MAX_BYTES) {
			throw new ApiException(ErrorCode.FILE_TOO_LARGE);
		}

		Attempt attempt = attemptRepository.save(Attempt.create(userId, gym, color, problem,
				in.mode(), in.source(), in.result(), in.recordedAt(), in.durationSec(),
				in.toppedAtSec(), in.markerAtSec(), in.markerSource()));
		String s3Key = "videos/" + userId + "/" + KEY_DATE.format(in.recordedAt()) + "/" + UUID.randomUUID() + ".mp4";
		Video video = videoRepository.save(Video.pending(attempt.getId(), userId, s3Key, in.contentType(), in.sizeBytes()));
		return new Created(attempt, video);
	}

	/** 값 자체의 형식 (400) */
	private static void validateShape(Input in) {
		boolean ok = in.gymId() != null && in.colorGradeId() != null && in.mode() != null && in.source() != null
				&& in.result() != null && in.recordedAt() != null && in.markerSource() != null
				&& in.durationSec() != null && in.durationSec().signum() > 0
				&& "video/mp4".equals(in.contentType())
				&& in.sizeBytes() != null && in.sizeBytes() > 0
				&& !(in.source() == AttemptSource.UPLOAD && in.mode() != AttemptMode.POSE);   // UPLOAD 는 POSE 만
		if (!ok) {
			throw new ApiException(ErrorCode.INVALID_REQUEST);
		}
	}

	/** 시각 관계 (422 INVALID_ATTEMPT_TIMING). 명세 501 요청 필드 정책. */
	static void validateTiming(Input in, Instant now) {
		BigDecimal d = in.durationSec();
		boolean ok = !in.recordedAt().isAfter(now.plus(RECORDED_AT_FUTURE_TOLERANCE))
				&& within(in.toppedAtSec(), d) && within(in.markerAtSec(), d)
				&& (in.result() == AttemptResult.TOPPED) == (in.toppedAtSec() != null)
				&& (in.markerAtSec() == null) == (in.markerSource() == MarkerSource.NONE)
				&& !(in.markerSource() == MarkerSource.MANUAL && in.source() != AttemptSource.UPLOAD);
		if (!ok) {
			throw new ApiException(ErrorCode.INVALID_ATTEMPT_TIMING);
		}
	}

	private static boolean within(BigDecimal sec, BigDecimal duration) {
		return sec == null || (sec.signum() >= 0 && sec.compareTo(duration) <= 0);
	}

	/** ROUTE 면 문제 필수, 문제는 같은 암장·같은 색·활성이어야 한다 (422 PROBLEM_MISMATCH) */
	private Problem resolveProblem(Input in, Gym gym, GymColorGrade color) {
		if (in.problemId() == null) {
			if (in.mode() == AttemptMode.ROUTE) {
				throw new ApiException(ErrorCode.PROBLEM_MISMATCH);
			}
			return null;
		}
		return problemRepository.findByIdAndActiveTrue(in.problemId())
				.filter(p -> p.getGymId().equals(gym.getId()) && p.getColorGrade().getId().equals(color.getId()))
				.orElseThrow(() -> new ApiException(ErrorCode.PROBLEM_MISMATCH));
	}
}
