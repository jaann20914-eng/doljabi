package com.doljabi.auth;

import com.doljabi.common.ApiException;
import com.doljabi.common.ErrorCode;
import com.doljabi.user.User;
import com.doljabi.user.UserRepository;
import com.doljabi.user.UserStatus;
import lombok.RequiredArgsConstructor;
import org.springframework.stereotype.Service;

/** 토큰 발급·재발급. 두 토큰을 발급하고 Refresh 해시를 Redis 에 저장한다 (회원당 1개). */
@Service
@RequiredArgsConstructor
public class AuthService {

	private final UserRepository userRepository;
	private final TokenService tokenService;
	private final RefreshTokenStore refreshTokenStore;

	public record Tokens(String accessToken, String refreshToken) {
	}

	public Tokens refresh(String refreshToken) {
		Long userId = tokenService.parseRefresh(refreshToken);
		User user = userRepository.findById(userId)
				.filter(u -> u.getStatus() == UserStatus.ACTIVE)
				.orElseThrow(() -> new ApiException(ErrorCode.UNAUTHORIZED));
		if (!refreshTokenStore.matches(user.getId(), refreshToken)) {
			throw new ApiException(ErrorCode.INVALID_REFRESH_TOKEN);
		}
		return issueAndStore(user.getId());   // 회전: 이전 Refresh 토큰은 즉시 무효
	}

	Tokens issueAndStore(Long userId) {
		String access = tokenService.issueAccess(userId);
		String refresh = tokenService.issueRefresh(userId);
		refreshTokenStore.save(userId, refresh);
		return new Tokens(access, refresh);
	}
}
