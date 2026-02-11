# novint_falcon_test

Novint Falcon 햅틱 디바이스의 기본 제어 예제 모음입니다.

## Novint Falcon이란?

Novint Falcon은 3-DOF(자유도) 병렬 링크 구조의 햅틱(force-feedback) 장치입니다.
사용자가 핸들을 움직이면 3축 위치를 감지하고, 역으로 3축 힘을 출력하여 촉각 피드백을 제공합니다.

이 저장소는 오픈소스 드라이버 **libnifalcon**을 기반으로 디바이스 제어 예제를 작성·테스트한 것입니다.

## 예제 (`examples/falcon_songwoo_test/`)

| 파일 | 설명 |
|------|------|
| `falcon_getCartensianPosiition.cpp` | 디바이스 초기화 → 호밍 → 3축 엔코더 값 읽기. 기본 초기화 시퀀스 전체를 보여주는 예제 |
| `falcon_getForce.cpp` | 엔코더 공간(조인트 수준)에서 직접 힘을 인가. 키네마틱 변환 없이 raw force 제어 |
| `falcon_getsetCartensianForce.cpp` | `FalconKinematicStamper`를 사용한 Cartesian 좌표계 힘 인가 및 Jacobian 역변환 기반 힘 역추정 |
| `falcon_setPosition.cpp` | 엔코더 공간 PD 제어로 목표 위치로 수렴시키는 위치 제어 예제 |
| `falcon_test` | 간단한 동작 확인용 테스트 바이너리 |

## 빌드

```bash
# 의존성: libusb-1.0, pkg-config
# VS Code task 또는 직접 빌드:
g++ -std=c++14 -g -O2 -DLIBNIFALCON_USE_LIBUSB \
    -I./include \
    examples/falcon_songwoo_test/<example>.cpp \
    src/core/FalconDevice.cpp \
    src/core/FalconFirmware.cpp \
    src/util/FalconCLIBase.cpp \
    src/cpp-optparse/OptionParser.cpp \
    src/comm/FalconCommLibUSB.cpp \
    src/firmware/FalconFirmwareNovintSDK.cpp \
    src/kinematic/FalconKinematicStamper.cpp \
    $(pkg-config --cflags --libs libusb-1.0) -lpthread \
    -o build/bin/<example>
```

VS Code에서는 `.vscode/tasks.json`의 **build_current_cpp** 태스크로 현재 열린 파일을 바로 빌드할 수 있습니다.

## References

- [libnifalcon (원본)](https://github.com/libnifalcon/libnifalcon) — Novint Falcon 오픈소스 드라이버
- [Novint Falcon Wikipedia](https://en.wikipedia.org/wiki/Novint_Technologies#Falcon) — 하드웨어 개요
- [Stamper Kinematics 논문](http://libnifalcon.wiki.sourceforge.net/space/content/wiki/KinematicsPage) — FalconKinematicStamper 참고 자료
- [libnifalcon 원본 README](doc/libnifalcon_original_README.asciidoc) — 라이브러리 구성, 빌드 요구사항, 포함된 예제 프로그램 등 상세 문서
