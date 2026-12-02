# H500 ESP32-S3 펌웨어

기존 `h500-esp32s3` 프로젝트에서 펌웨어 빌드에 필요한 소스와 설정을 정리한 Git용 복사본입니다.

- `main`, `components`: 앱 소스, 음원 팩과 프로젝트 로컬 컴포넌트
- `tools`: 음원 팩 생성과 마이크 분석 도구
- `partitions.csv`, `sdkconfig*`: 플래시 파티션과 현재 빌드 설정
- `dependencies.lock`, `main/idf_component.yml`: 관리 컴포넌트의 의존성과 잠금 정보

## 빌드

ESP-IDF 환경을 설정한 뒤 `idf.py build`를 사용합니다. 관리 컴포넌트는 처음 빌드할 때 다운로드될 수 있으므로 네트워크와 지정된 패키지 버전이 필요합니다. 원본 개발 환경은 ESP-IDF 5.5.4를 사용했습니다.

## 내장 음원

ESP 내장 음원의 구성과 수정 방법은 [음원 설명서](main/LOCAL_WAV.md)를 참고하세요.

---

# 中文说明：H500 ESP32-S3 固件

本目录是从原 `h500-esp32s3` 项目整理出的 Git 副本，包含构建固件所需的源码和配置。

- `main`、`components`：应用源码、音频资源包与项目本地组件。
- `tools`：音频资源包生成及麦克风分析工具。
- `partitions.csv`、`sdkconfig*`：Flash 分区与当前构建配置。
- `dependencies.lock`、`main/idf_component.yml`：托管组件依赖及锁定信息。

## 构建

配置 ESP-IDF 环境后执行 `idf.py build`。首次构建可能需要联网下载锁定版本的托管组件。原开发环境使用 ESP-IDF 5.5.4；本副本尚未进行实际构建验证。

为避免向仓库公开 Wi-Fi 接入信息，副本中 `sdkconfig` 的 Wi-Fi SSID 与密码已清空。若需要 Wi-Fi，请在构建环境中单独配置，或通过设备配置流程设置。其他设置保留原值。

## 内置音频

ESP 内置音频的组成与修改方法请参阅[音频说明](main/LOCAL_WAV.md)。

本副本不包含 `build`、`build_files`、`managed_components`、ESP 日志、麦克风测试录音、与 PC 绑定的 IDE 配置以及本地测试产物。原 `docs` 和 `harness` 测试文档也未包含；需要的测试记录请另行保存。
