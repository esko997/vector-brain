plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.android)
    alias(libs.plugins.kotlin.compose)
    alias(libs.plugins.kotlin.serialization)
}

val defaultServerUrl = (project.findProperty("vectorBrainDefaultUrl") as String?)
    ?.trim()
    ?.replace("\"", "")
    ?: ""

val customDebugKeystorePath = (project.findProperty("androidDebugKeystore") as String?)
    ?.trim()
    ?.takeIf { it.isNotEmpty() }
    ?: System.getenv("ANDROID_DEBUG_KEYSTORE")?.trim()?.takeIf { it.isNotEmpty() }

android {
    namespace = "io.github.esko997.vectorbrain"
    compileSdk = 35

    signingConfigs {
        getByName("debug") {
            if (customDebugKeystorePath != null) {
                storeFile = file(customDebugKeystorePath)
                storePassword = (project.findProperty("androidDebugStorePassword") as String?) ?: "android"
                keyAlias = (project.findProperty("androidDebugKeyAlias") as String?) ?: "androiddebugkey"
                keyPassword = (project.findProperty("androidDebugKeyPassword") as String?) ?: "android"
            }
        }
    }

    defaultConfig {
        applicationId = "io.github.esko997.vectorbrain"
        minSdk = 29
        targetSdk = 35
        versionCode = 12
        versionName = "0.4.8"
        buildConfigField("String", "DEFAULT_SERVER_URL", "\"$defaultServerUrl\"")
        ndk {
            abiFilters += "arm64-v8a"
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro",
            )
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    testOptions.unitTests.isReturnDefaultValues = true

    buildFeatures {
        compose = true
        buildConfig = true
    }
}

kotlin {
    compilerOptions {
        jvmTarget.set(org.jetbrains.kotlin.gradle.dsl.JvmTarget.JVM_17)
    }
}

dependencies {
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.lifecycle.runtime.ktx)
    implementation(libs.androidx.activity.compose)
    implementation(libs.androidx.lifecycle.viewmodel.compose)
    implementation(platform(libs.androidx.compose.bom))
    implementation(libs.androidx.compose.ui)
    implementation(libs.androidx.compose.ui.tooling.preview)
    implementation(libs.androidx.compose.material3)
    implementation(libs.androidx.compose.material.icons.extended)
    implementation(libs.kotlinx.serialization.json)
    implementation(libs.kotlinx.coroutines.android)
    implementation(libs.okhttp)
    testImplementation(libs.junit)
    testImplementation(libs.mockwebserver)
}
