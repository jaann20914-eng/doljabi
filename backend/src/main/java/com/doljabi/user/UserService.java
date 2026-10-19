package com.doljabi.user;

import com.doljabi.bodyprofile.BodyProfileRepository;
import com.doljabi.common.ApiException;
import com.doljabi.common.ErrorCode;
import lombok.RequiredArgsConstructor;
import org.springframework.stereotype.Service;
import org.springframework.transaction.annotation.Transactional;

@Service
@RequiredArgsConstructor
@Transactional
public class UserService {

	private final UserRepository userRepository;
	private final UserConsentRepository consentRepository;
	private final BodyProfileRepository bodyProfileRepository;

	public record LoginResult(User user, boolean isNewUser, boolean restored) {
	}

	/** Google sub 로 회원을 찾아 없으면 만들고, 탈퇴 유예면 복구한다. (로그인 API 처리 순서 3~6) */
	public LoginResult loginOrSignUp(String googleSub, String email) {
		User user = userRepository.findByGoogleSub(googleSub).orElse(null);
		if (user == null) {
			return new LoginResult(userRepository.save(User.signUp(googleSub, email)), true, false);
		}
		boolean restored = false;
		switch (user.getStatus()) {
			case WITHDRAW_PENDING -> {
				user.restore();
				restored = true;
			}
			case DELETED -> {
				// 30일 삭제가 아직 안 돈 DELETED 행은 지우고 새 회원으로 만든다 (google_sub 가 UNIQUE 라 행을 겹칠 수 없다)
				userRepository.delete(user);
				userRepository.flush();
				return new LoginResult(userRepository.save(User.signUp(googleSub, email)), true, false);
			}
			default -> {
			}
		}
		if (email != null) {
			user.updateEmail(email);
		}
		return new LoginResult(user, false, restored);
	}

	public User getUser(Long userId) {
		return userRepository.findById(userId).orElseThrow(() -> new ApiException(ErrorCode.UNAUTHORIZED));
	}

	/** 트랜잭션 밖(AuthService)에서 부를 때 쓰는 버전. */
	public OnboardingStatus onboardingStatusOf(Long userId) {
		return onboardingStatus(getUser(userId));
	}

	/** 온보딩 상태를 계산하고 users.onboarding_completed 도 맞춘다. */
	public OnboardingStatus onboardingStatus(User user) {
		boolean nicknameSet = user.getNickname() != null;
		boolean consentDone = latestAgreed(user.getId(), ConsentType.BODY_INFO)
				&& latestAgreed(user.getId(), ConsentType.VIDEO_STORAGE);
		boolean bodyProfileDone = bodyProfileRepository.existsById(user.getId());
		OnboardingStatus status = OnboardingStatus.of(nicknameSet, consentDone, bodyProfileDone);
		user.markOnboarding(status.completed());
		return status;
	}

	private boolean latestAgreed(Long userId, ConsentType type) {
		return consentRepository.findTopByUserIdAndConsentTypeOrderByAgreedAtDesc(userId, type)
				.map(UserConsent::isAgreed)
				.orElse(false);
	}
}
