package com.doljabi.analysis;

import org.springframework.data.jpa.repository.JpaRepository;

import java.util.Optional;

public interface AnalysisRequestRepository extends JpaRepository<AnalysisRequest, Long> {

	/** 시도의 최신 분석 요청 1건 */
	Optional<AnalysisRequest> findTopByAttemptIdOrderByRequestedAtDesc(Long attemptId);
}
