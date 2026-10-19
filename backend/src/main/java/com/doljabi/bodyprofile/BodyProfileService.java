package com.doljabi.bodyprofile;

import com.doljabi.common.ApiException;
import com.doljabi.common.ErrorCode;
import com.doljabi.user.User;
import com.doljabi.user.UserService;
import lombok.RequiredArgsConstructor;
import org.springframework.stereotype.Service;
import org.springframework.transaction.annotation.Transactional;

import java.math.BigDecimal;
import java.math.RoundingMode;

@Service
@RequiredArgsConstructor
@Transactional
public class BodyProfileService {

	private final BodyProfileRepository bodyProfileRepository;
	private final UserService userService;

	/** PUT 요청 본문. gender 는 값 오류를 422 로 내리기 위해 문자열로 받는다. */
	public record Input(BigDecimal heightCm, BigDecimal weightKg, BigDecimal armSpanCm,
			BigDecimal gripStrengthKg, Integer age, String gender) {
	}

	public record Saved(BodyProfile profile, boolean onboardingCompleted) {
	}

	@Transactional(readOnly = true)
	public BodyProfile get(Long userId) {
		return bodyProfileRepository.findById(userId)
				.orElseThrow(() -> new ApiException(ErrorCode.BODY_PROFILE_NOT_FOUND));
	}

	/** 등록·수정 (upsert). 팔길이 없으면 키 × 1.0 (P-07). */
	public Saved put(Long userId, Input in) {
		BigDecimal height = require(in.heightCm(), "키", 100, 250, "cm");
		BigDecimal weight = require(in.weightKg(), "몸무게", 20, 250, "kg");
		BigDecimal armSpan = optional(in.armSpanCm(), "팔길이", 100, 280, "cm");
		BigDecimal grip = optional(in.gripStrengthKg(), "악력", 0, 150, "kg");
		if (in.age() != null && (in.age() < 1 || in.age() > 120)) {
			throw new ApiException(ErrorCode.INVALID_BODY_PROFILE, "나이는 1~120 사이로 입력해 주세요.");
		}
		Gender gender = parseGender(in.gender());

		boolean estimated = armSpan == null;
		if (estimated) {
			armSpan = height;   // 키 × 1.0
		}
		User user = userService.getUser(userId);
		BodyProfile profile = bodyProfileRepository.findById(userId).orElseGet(() -> BodyProfile.create(userId));
		profile.replace(height, weight, armSpan, estimated, grip,
				in.age() == null ? null : in.age().shortValue(), gender);
		profile = bodyProfileRepository.saveAndFlush(profile);
		boolean completed = userService.onboardingStatus(user).completed();
		return new Saved(profile, completed);
	}

	private static BigDecimal require(BigDecimal value, String label, int min, int max, String unit) {
		if (value == null) {
			throw new ApiException(ErrorCode.INVALID_BODY_PROFILE, label + "를 입력해 주세요.");
		}
		return optional(value, label, min, max, unit);
	}

	private static BigDecimal optional(BigDecimal value, String label, int min, int max, String unit) {
		if (value == null) {
			return null;
		}
		if (value.compareTo(BigDecimal.valueOf(min)) < 0 || value.compareTo(BigDecimal.valueOf(max)) > 0) {
			throw new ApiException(ErrorCode.INVALID_BODY_PROFILE,
					label + "는 " + min + "~" + max + unit + " 사이로 입력해 주세요.");
		}
		return value.setScale(1, RoundingMode.HALF_UP);
	}

	private static Gender parseGender(String raw) {
		if (raw == null) {
			return null;
		}
		try {
			return Gender.valueOf(raw);
		}
		catch (IllegalArgumentException e) {
			throw new ApiException(ErrorCode.INVALID_BODY_PROFILE, "성별은 MALE 또는 FEMALE 이어야 합니다.");
		}
	}
}
