package com.doljabi.attempt;

import org.springframework.data.jpa.repository.JpaRepository;

import java.util.Optional;

public interface VideoRepository extends JpaRepository<Video, Long> {

	Optional<Video> findByAttemptId(Long attemptId);
}
