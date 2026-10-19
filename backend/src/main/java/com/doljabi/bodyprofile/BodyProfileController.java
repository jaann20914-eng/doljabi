package com.doljabi.bodyprofile;

import com.doljabi.auth.AuthUser;
import com.doljabi.common.ApiResponse;
import com.doljabi.common.Times;
import lombok.RequiredArgsConstructor;
import org.springframework.security.core.annotation.AuthenticationPrincipal;
import org.springframework.web.bind.annotation.GetMapping;
import org.springframework.web.bind.annotation.PutMapping;
import org.springframework.web.bind.annotation.RequestBody;
import org.springframework.web.bind.annotation.RequestMapping;
import org.springframework.web.bind.annotation.RestController;

import java.math.BigDecimal;
import java.time.OffsetDateTime;

@RestController
@RequestMapping("/api/v1/users/me/body-profile")
@RequiredArgsConstructor
public class BodyProfileController {

	private final BodyProfileService bodyProfileService;

	public record Tpose(boolean uploaded, String imageUrl, OffsetDateTime uploadedAt) {
	}

	public record GetResponse(BigDecimal heightCm, BigDecimal weightKg, BigDecimal armSpanCm, boolean armSpanEstimated,
			BigDecimal gripStrengthKg, Short age, Gender gender, Tpose tpose, OffsetDateTime updatedAt) {
	}

	public record PutResponse(BigDecimal heightCm, BigDecimal weightKg, BigDecimal armSpanCm, boolean armSpanEstimated,
			BigDecimal gripStrengthKg, Short age, Gender gender, boolean onboardingCompleted, OffsetDateTime updatedAt) {
	}

	/** 301. 신체 정보 조회 */
	@GetMapping
	public ApiResponse<GetResponse> get(@AuthenticationPrincipal AuthUser auth) {
		BodyProfile p = bodyProfileService.get(auth.userId());
		// ponytail: imageUrl 은 S3 연결(교보재 승인) 뒤 Presigned GET URL(10분) 로 채운다. 지금은 null.
		Tpose tpose = new Tpose(p.getTposeImageKey() != null, null, Times.kst(p.getTposeUploadedAt()));
		return ApiResponse.ok("조회에 성공했습니다.", new GetResponse(
				p.getHeightCm(), p.getWeightKg(), p.getArmSpanCm(), p.isArmSpanEstimated(),
				p.getGripStrengthKg(), p.getAge(), p.getGender(), tpose, Times.kst(p.getUpdatedAt())));
	}

	/** 302. 신체 정보 등록·수정 */
	@PutMapping
	public ApiResponse<PutResponse> put(@AuthenticationPrincipal AuthUser auth,
			@RequestBody BodyProfileService.Input request) {
		BodyProfileService.Saved saved = bodyProfileService.put(auth.userId(), request);
		BodyProfile p = saved.profile();
		return ApiResponse.ok("신체 정보가 저장되었습니다.", new PutResponse(
				p.getHeightCm(), p.getWeightKg(), p.getArmSpanCm(), p.isArmSpanEstimated(),
				p.getGripStrengthKg(), p.getAge(), p.getGender(), saved.onboardingCompleted(),
				Times.kst(p.getUpdatedAt())));
	}
}
