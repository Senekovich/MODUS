# 降下と走行のシミュレーション

設計の初期段階で、パラシュートによる降下と左右の車輪の速度差による旋回を Simulink R2026b でモデル化しました。

| モデル | 計算内容 |
|---|---|
| [descent_terminal_velocity.slx](simulink/descent_terminal_velocity.slx) | 降下中の速度と終端速度。質量 1.0 kg、抗力係数 1.2、面積 0.4 m² の条件で計算します。 |
| [differential_drive.slx](simulink/differential_drive.slx) | 左右の車輪の速度から機体の位置と向きを求めます。車輪半径は 0.07 m、輪距は 0.2 m です。 |

降下モデルはパラシュートの寸法を変更する前のものです。現在の直径 1,300 mm での終端速度は、[技術概要の比較表](../docs/cansat-overview.md#パラシュートの直径変更)にまとめています。

## モデルを開く前に

3D 表示には Simulink 3D Animation と機体の STL ファイルが必要です。MathWorks が配布する STL は同梱していません。手元の機体モデルを `CanSat.stl` という名前で `simulation/simulink/` に置いてから実行してください。

以前の資料で使っているファイル名は、降下モデルが `cansatsim.slx`、走行モデルが `cansatsim2.slx` です。
