// 機構・制御の調整パラメータ（ハードウェア非依存。ピン割り当ては src/pins.h）
#pragma once

#include <stdint.h>

#include "mechanism_params.h"

namespace cfg {

// ---------------- 機構 ----------------
constexpr float kCellMm = 180.0f;
constexpr float kPostHalfMm = 6.0f;           // 柱（12 mm 角）の半分
// 左右の壁センサ: 基板の前端より内側から斜め前（mech::kSideSensorAngleDeg）に向け、横の壁を見る（mechanism/jansen/body.py）。
// kSideLookAheadMm: 区画中央にいるとき、光が横の壁に当たる点の機体中心からの前方距離 [mm]。壁切れ・横壁の読み取りはこの点で考える。
constexpr float kSideLookAheadMm = mech::kSideLookAheadMm;
// 区画中央にいるときの、各センサから壁面までの光の長さ [mm]（壁面は区画中心から 84 mm）
constexpr float kSideWallDistMm = mech::kSideBeamToWallMm;
// 光の長さの変化 → 横ずれ への換算（横に δ ずれると光の長さは δ / sin(向き) 変わる）
constexpr float kSideBeamSin = mech::kSideSensorSin;
constexpr float kFrontWallDistMm = 84.0f - mech::kFrontSensorForwardMm;
constexpr float kFrontSensorSpanMm = 2.0f * mech::kFrontSensorLateralMm;  // FL と FR の左右間隔
constexpr float kEncoderCountsPerMotorRev = 28.0f;  // 7 極対 x 4 逓倍
constexpr float kGearRatio = 59.0f;                 // N20 ウォームギヤ 6 V 59:1（docs/hardware.md）
constexpr float kCountsPerCrankRev = kEncoderCountsPerMotorRev * kGearRatio;
// 片側の左右モータ取り付け向き補正（前進でカウントが増えるように）
constexpr int kMotorLSign = 1;
constexpr int kMotorRSign = -1;
// 超信地旋回の実効トレッド [mm]（初期値は左右脚群の中心間距離。旋回はジャイロで閉ループ）
constexpr float kEffectiveTreadMm = mech::kLegGroupPitchMm;
// 1 回転あたり前進量の補正係数（モード 3 で実測距離 / 理論距離 から調整）。
// 理論値は脚の滑りをモデル化した近似なので、実機では数 % ずれる。
constexpr float kTravelCorrection = 1.00f;
constexpr float kMmPerCrankRev = mech::kTravelMmPerRev * kTravelCorrection;

// ---------------- 制御 ----------------
constexpr float kControlHz = 1000.0f;
constexpr float kDt = 1.0f / kControlHz;

constexpr float kSearchSpeed = 90.0f;    // [mm/s] 探索 (≈1.7 rev/s)。速度ごとの比較は docs/design.md
// [mm/s] 最短走行 (≈5.0 rev/s = 298 rpm)。モータの見積りの上限は 2S 公称で約 290、満充電で約 330 mm/s。
// 上限の 9 割にして、左右の速度差（向き・中央寄せの補正）の余裕を残す。300 mm/s では両輪が PWM いっぱいになって
// 曲がれず、走行シミュレーションで壁に当たった（docs/design.md「6.3 モータの選定」）
constexpr float kFastSpeed = 270.0f;
constexpr float kAccel = 1500.0f;        // [mm/s^2]。270 mm/s まで 0.18 s・24 mm（足の摩擦の上限 μg ≈ 5900 より十分小さい）
constexpr float kTurnRate = 180.0f;      // [deg/s]
constexpr float kTurnAccel = 540.0f;     // [deg/s^2]

constexpr float kMaxCrankRps = 5.55f;  // duty 1.0 でのクランク回転数（59:1 を 2S 公称 7.4 V で無負荷 333 rpm。フィードフォワード用）
// クランク回転速度 PID (誤差 rev/s -> PWM duty [-1, 1])
constexpr float kCrankKp = 0.6f, kCrankKi = 6.0f, kCrankKd = 0.0f;
// 直進時の距離フィードバック (誤差 mm -> 速度補正 mm/s)
constexpr float kDistanceKp = 4.0f;
// 直進時の向き保持 (誤差 deg -> 角速度補正 deg/s)
constexpr float kHeadingKp = 4.0f;
// 左右壁による中央寄せ (横ずれ mm -> 角速度補正 deg/s)
constexpr float kWallCenterKp = 1.0f;
// 中央寄せの積分: 壁から見たずれを向きの基準に反映する速さ (横ずれ mm -> deg/s)
constexpr float kWallTrimGain = 0.2f;
// 前壁補正 (距離誤差 mm -> 速度 mm/s, 傾き deg -> 角速度 deg/s)
constexpr float kAlignDistKp = 3.0f;
constexpr float kAlignAngleKp = 8.0f;
// 旋回時の角速度追従 (誤差 deg/s -> 角速度補正 deg/s)
constexpr float kYawRateKp = 1.5f;
// 旋回時の角度追従 (誤差 deg -> 角速度補正 deg/s)。足の横滑りで実効が落ちるので直進より強くする
constexpr float kTurnAngleKp = 15.0f;

constexpr float kBatteryCutoffV = 6.6f;  // 2S LiPo 下限

}  // namespace cfg
