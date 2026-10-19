package com.doljabi.auth;

import com.doljabi.common.ApiResponse;
import jakarta.validation.Valid;
import jakarta.validation.constraints.NotBlank;
import lombok.RequiredArgsConstructor;
import org.springframework.web.bind.annotation.PostMapping;
import org.springframework.web.bind.annotation.RequestBody;
import org.springframework.web.bind.annotation.RequestMapping;
import org.springframework.web.bind.annotation.RestController;

@RestController
@RequestMapping("/api/v1/auth")
@RequiredArgsConstructor
public class AuthController {

	private final AuthService authService;

	public record RefreshRequest(@NotBlank String refreshToken) {
	}

	/** 102. 토큰 재발급 */
	@PostMapping("/refresh")
	public ApiResponse<AuthService.Tokens> refresh(@Valid @RequestBody RefreshRequest request) {
		return ApiResponse.ok("토큰이 재발급되었습니다.", authService.refresh(request.refreshToken()));
	}
}
