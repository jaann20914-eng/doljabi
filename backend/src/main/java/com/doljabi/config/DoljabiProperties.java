package com.doljabi.config;

import org.springframework.boot.context.properties.ConfigurationProperties;

import java.time.Duration;

/** application.yml 의 doljabi.* 설정. */
@ConfigurationProperties("doljabi")
public record DoljabiProperties(Token token, Google google, Gym gym, Ai ai) {

	/** 로그인 토큰(Redis 저장) 수명 */
	public record Token(Duration accessTtl, Duration refreshTtl) {
	}

	public record Google(String clientId) {
	}

	public record Gym(int nearbyRadiusM) {
	}

	public record Ai(String baseUrl) {
	}
}
