package com.doljabi;

import org.springframework.boot.SpringApplication;
import org.springframework.boot.autoconfigure.SpringBootApplication;
import org.springframework.boot.context.properties.ConfigurationPropertiesScan;

@SpringBootApplication
@ConfigurationPropertiesScan   // application.yml 의 doljabi.* 를 DoljabiProperties 로 읽는다
public class DoljabiApplication {

	public static void main(String[] args) {
		SpringApplication.run(DoljabiApplication.class, args);
	}

}
