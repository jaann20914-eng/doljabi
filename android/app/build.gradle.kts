import java.util.Properties

plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.compose)
    alias(libs.plugins.ksp)
    alias(libs.plugins.hilt)
}

// 서명 값은 로컬에서는 local.properties, Jenkins 에서는 환경변수에서 같은 이름으로 읽는다 (infra/SECRETS.md §3)
val localProperties =
    Properties().apply {
        val file = rootProject.file("local.properties")
        if (file.exists()) file.inputStream().use { load(it) }
    }

fun signingValue(name: String): String? =
    localProperties.getProperty(name) ?: providers.environmentVariable(name).orNull

val debugKeystorePath = signingValue("DEBUG_KEYSTORE_PATH")
val releaseKeystorePath = signingValue("KEYSTORE_PATH")

if (debugKeystorePath == null) {
    logger.warn(
        "DEBUG_KEYSTORE_PATH 가 없어 이 PC 의 기본 debug 키로 서명해요. Google 로그인이 안 되니 android/README.md 의 서명 절을 보세요"
    )
}

android {
    namespace = "com.doljabi.app"
    compileSdk {
        version = release(37)
    }

    defaultConfig {
        applicationId = "com.doljabi.app"
        // 요구사항 NFR-07: Android 15(API 35) 이상
        minSdk = 35
        targetSdk = 37
        versionCode = 1
        versionName = "1.0"

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
    }

    signingConfigs {
        // 팀 공용 debug 키 (S15P31A203-83). 별칭·비밀번호는 안드로이드 기본 debug 값이라 경로만 받는다
        getByName("debug") {
            if (debugKeystorePath != null) {
                storeFile = file(debugKeystorePath)
                storePassword = "android"
                keyAlias = "androiddebugkey"
                keyPassword = "android"
            }
        }
        create("release") {
            if (releaseKeystorePath != null) {
                storeFile = file(releaseKeystorePath)
                storePassword = signingValue("KEYSTORE_PASSWORD")
                keyAlias = signingValue("KEY_ALIAS")
                keyPassword = signingValue("KEY_PASSWORD")
            }
        }
    }

    buildTypes {
        release {
            // release 키 값이 없으면 서명 안 된 APK·AAB 가 나온다
            if (releaseKeystorePath != null) {
                signingConfig = signingConfigs.getByName("release")
            }
            optimization {
                enable = true
                packageScope = setOf("androidx.**", "kotlin.**", "kotlinx.**")
            }
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }
    buildFeatures {
        compose = true
    }
}

dependencies {
    implementation(platform(libs.androidx.compose.bom))
    implementation(libs.androidx.activity.compose)
    implementation(libs.androidx.compose.material3)
    implementation(libs.androidx.compose.ui)
    implementation(libs.androidx.compose.ui.graphics)
    implementation(libs.androidx.compose.ui.tooling.preview)
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.lifecycle.runtime.ktx)
    implementation(libs.hilt.android)
    ksp(libs.hilt.compiler)
    testImplementation(libs.junit)
    androidTestImplementation(platform(libs.androidx.compose.bom))
    androidTestImplementation(libs.androidx.compose.ui.test.junit4)
    androidTestImplementation(libs.androidx.espresso.core)
    androidTestImplementation(libs.androidx.junit)
    debugImplementation(libs.androidx.compose.ui.test.manifest)
    debugImplementation(libs.androidx.compose.ui.tooling)
}
