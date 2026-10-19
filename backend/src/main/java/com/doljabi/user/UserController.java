package com.doljabi.user;

import com.doljabi.auth.AuthUser;
import com.doljabi.common.ApiResponse;
import jakarta.validation.Valid;
import jakarta.validation.constraints.NotBlank;
import lombok.RequiredArgsConstructor;
import org.springframework.security.core.annotation.AuthenticationPrincipal;
import org.springframework.web.bind.annotation.GetMapping;
import org.springframework.web.bind.annotation.PutMapping;
import org.springframework.web.bind.annotation.RequestBody;
import org.springframework.web.bind.annotation.RequestMapping;
import org.springframework.web.bind.annotation.RequestParam;
import org.springframework.web.bind.annotation.RestController;

@RestController
@RequestMapping("/api/v1/users")
@RequiredArgsConstructor
public class UserController {

	private final UserService userService;

	/** 202. 닉네임 중복 확인 */
	@GetMapping("/nickname/check")
	public ApiResponse<UserService.NicknameCheck> checkNickname(@AuthenticationPrincipal AuthUser auth,
			@RequestParam String nickname) {
		UserService.NicknameCheck result = userService.checkNickname(auth.userId(), nickname);
		String message = result.available() ? "사용할 수 있는 닉네임입니다."
				: "DUPLICATED".equals(result.reason()) ? "이미 사용 중인 닉네임입니다."
				: "닉네임 형식이 올바르지 않습니다.";
		return ApiResponse.ok(message, result);
	}

	public record NicknameRequest(@NotBlank String nickname) {
	}

	public record NicknameResponse(String nickname, boolean onboardingCompleted) {
	}

	/** 203. 닉네임 등록·변경 */
	@PutMapping("/me/nickname")
	public ApiResponse<NicknameResponse> changeNickname(@AuthenticationPrincipal AuthUser auth,
			@Valid @RequestBody NicknameRequest request) {
		OnboardingStatus status = userService.changeNickname(auth.userId(), request.nickname());
		return ApiResponse.ok("닉네임이 저장되었습니다.",
				new NicknameResponse(request.nickname().strip(), status.completed()));
	}
}
