# 停止からのセンサーレス起動 — 鏡行列と高周波注入 (HFI)

モデル [`06-foc-pwm-ipmsm-hfi`](https://github.com/Toshiaki-Saka/bldc-foc-sim/tree/master/06-foc-pwm-ipmsm-hfi) の理論です。

---

## 1. 何を解決するのか

[誘起電圧オブザーバ](sensorless.md) は、磁石が回ることで生じる電圧から角度を求める。停止中は電圧が出ないため、モデル 04 / 05 では起動から 250 ms のあいだ真のロータ角を与えていた。

モデル 06 は、ロータの**突極性**（向きによるインダクタンスの違い、$`L_d \neq L_q`$）を手がかりにして、この真値の注入をなくす。

| 速度域 | 手がかり | 方法 |
|--------|----------|------|
| 停止・低速 | 突極性 | 高周波注入 (HFI) |
| 中速・高速 | 誘起電圧 | 拡張誘起電圧 (EEMF) |

---

## 2. 鏡行列

d 軸から角度 $`\theta`$ だけずれた座標で見たインダクタンスは、次の 2 つに分けられる。

```math
L(\theta) = L_i I + L_m Q(\theta), \qquad
Q(\theta) = \begin{bmatrix} \cos 2\theta & \sin 2\theta \cr \sin 2\theta & -\cos 2\theta \end{bmatrix}
```

```math
L_i = \frac{L_d + L_q}{2}, \qquad L_m = \frac{L_d - L_q}{2}
```

$`Q(\theta)`$ は、角度 $`\phi`$ のベクトルを角度 $`2\theta - \phi`$ に移す。**d 軸を鏡とする反転**である。ロータ位置は $`L_m Q(\theta)`$ の項だけに現れるので、この項を取り出せば角度が分かる。

表面磁石型では $`L_d \approx L_q`$ で $`L_m \approx 0`$ となる。鏡の像が消えるため、この方法は使えない。

---

## 3. 高周波注入

推定 d 軸に電圧 $`V_h \cos \omega_h t`$ を加える。推定誤差を $`\Delta = \theta - \hat{\theta}`$ とする。高周波では抵抗の影響が小さいので、電流は $`L^{-1}`$ で決まる。

```math
L^{-1}(\Delta) = \frac{L_i I - L_m Q(\Delta)}{L_d L_q}
```

```math
\begin{bmatrix} i_{dh} \cr i_{qh} \end{bmatrix}
= \frac{V_h}{\omega_h L_d L_q}
\begin{bmatrix} L_i - L_m \cos 2\Delta \cr -L_m \sin 2\Delta \end{bmatrix} \sin \omega_h t
```

推定が正しければ（$`\Delta = 0`$）、q 軸に高周波電流は出ない。q 軸に出た量が、そのまま角度のずれを表す。

- **起動直後**: d 軸と q 軸の両方を読み、$`\Delta = \frac{1}{2} \mathrm{atan2}(\sin 2\Delta, \cos 2\Delta)`$ を直接計算する。どの初期角でも 1 回で求まる。
- **その後**: q 軸の $`\sin 2\Delta`$ がゼロになるように追従する。

注入は 1 kHz、制御周期は 50 µs（1 周期あたり 20 サンプル）である。1 周期ぶんの移動平均で、基本波と高周波を分離する。

---

## 4. N 極と S 極の判別

$`\sin 2\Delta`$ は 180° ごとに同じ値になるため、N 極と S 極を区別できない。そこで磁気飽和を使う。

推定 d 軸の正と負に、同じ大きさの短い電圧パルスを加える。磁石と同じ向きに磁化すると鉄心が飽和し、インダクタンスが下がって電流が大きくなる。**電流が大きいほうが N 極**である。差が 5 ％ に満たなければ、向きを確定できないとして起動を中止する。

---

## 5. 拡張誘起電圧

$`L_d \neq L_q`$ の場合、モデル 04 のオブザーバはそのままでは使えない。電圧方程式を次の形に整理すると、位置の情報が右端の項にまとまる。

```math
\begin{bmatrix} v_d \cr v_q \end{bmatrix}
= \begin{bmatrix} R + p L_d & -\omega_e L_q \cr \omega_e L_q & R + p L_d \end{bmatrix}
\begin{bmatrix} i_d \cr i_q \end{bmatrix}
+ \begin{bmatrix} 0 \cr E \end{bmatrix}
```

```math
E = \omega_e \left( (L_d - L_q) i_d + \psi \right) - (L_d - L_q) \thinspace p i_q
```

ここで $`p`$ は微分演算子である。推定軸では $`(-E \sin \Delta, \thickspace E \cos \Delta)`$ と見えるため、2 成分の比から $`\Delta`$ が求まる。

---

## 6. 切り替え

2 つの誤差信号を、電気角速度 200〜350 rad/s のあいだで線形に混ぜ、**1 つの追従オブザーバ**に入力する。角度を持つ状態が 1 つだけなので、切り替え時に角度が飛ばない。

オブザーバは角度・速度・負荷外乱を推定する 3 次系で、3 つの極をすべて 150 rad/s に置く。電流から計算した自身のトルクはフィードフォワードする。

---

## 7. モデルの限界

- $`L_q`$ と飽和特性は説明用の仮定値であり、特定のモータのデータではない。
- 起動シーケンス中はロータが停止していることを前提とする。
- q 軸電流による飽和（交差飽和）、空間高調波、デッドタイムは含まない。実機ではいずれも HFI の誤差要因になる。
- 電圧は PWM 1 周期の平均値で与える。PWM の波形そのものは出力しない。

---

## 関連ドキュメント

- [`sensorless.md`](sensorless.md) — 誘起電圧オブザーバ（モデル 04 / 05）
- [`motor-model.md`](motor-model.md) — SPMSM の電圧方程式
- [`foc.md`](foc.md) — MTPA と弱め界磁
