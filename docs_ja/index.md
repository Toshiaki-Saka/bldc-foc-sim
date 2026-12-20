# bldc-foc-sim 理論ドキュメント

三相ブラシレスモータ (BLDC / PMSM) のベクトル制御 (FOC) と電動パワーステアリング (EPS) に関する理論資料です。

---

## 理論ドキュメント一覧

| ドキュメント | 内容 |
|-------------|------|
| [モータモデル](theory/motor-model.md) | dq 軸電圧方程式・機械方程式・離散化 |
| [座標変換](theory/coordinate-transform.md) | Clarke 変換・Park 変換の数学 |
| [ベクトル制御 (FOC)](theory/foc.md) | PI 制御・デカップリング・A/B 型モデル比較 |
| [PI ゲイン設計](theory/pi-tuning.md) | 極配置法によるゲイン算出 |
| [PWM インバータ](theory/pwm-inverter.md) | 三相ブリッジ・中点変調・電圧飽和解析 |
| [センサーレス制御](theory/sensorless.md) | 誘起電圧オブザーバ・PLL・起動シーケンス |
| [停止からのセンサーレス起動](theory/ipmsm-hfi.md) | 鏡行列・高周波注入 (HFI)・極性判別・拡張誘起電圧・デッドタイム・故障検知 |
| [弱め界磁](theory/field-weakening.md) | 電圧の上限・電圧フィードバック・角度オブザーバの安定性 |
| [電動パワーステアリング](theory/eps.md) | EPS 機構・アシストマップ・制御ブロック図 |
| [波形差の解析](theory/waveform-analysis.md) | A 型 vs B 型、センサーレス立ち上がりの実測解析 |
| [機能安全](theory/functional-safety.md) | 車載主要システム HARA 網羅版・ASIL・ISO 26262 安全要求導出フロー |

---

## ドキュメントの読み方

```
motor-model.md          ← モータの基礎方程式を理解する
      │
coordinate-transform.md ← 座標変換 (Clarke/Park) を理解する
      │
foc.md                  ← ベクトル制御の全体像を把握する
      │
pi-tuning.md            ← PI ゲインの設計法を学ぶ
      │
pwm-inverter.md         ← PWM 駆動の現実的な制約を理解する
      │
sensorless.md           ← 位置センサレス制御を学ぶ
      │
ipmsm-hfi.md            ← 停止状態からのセンサレス起動を学ぶ
field-weakening.md      ← 電圧の限界を超えて回す方法を学ぶ
      │
eps.md                  ← EPS への応用を理解する
      │
functional-safety.md    ← 機能安全 (HARA / ISO 26262) を理解する
```

---

## ローカルでの閲覧

```sh
pip install -r requirements-docs.txt
mkdocs serve
```

ブラウザで `http://localhost:8000` を開くと数式が正しくレンダリングされます。
