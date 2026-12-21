# WRO2027

MOTION 2350 Pro の制御、XIAO nRF52840 の BLE 中継、PC での記録・同定・検証を一つのリポジトリで扱う。方針は [統合指示書](WRO2027_MASTER_DEVELOPMENT.txt)、検証範囲は [台帳](REVIEW_STATUS.md)、再開点は [引継ぎ](SESSION_HANDOFF.md) を参照。

**既定は Passive、enable=false、powerVerified=false、左右の mm/count は未設定。** 起動や通信で駆動しない。試験は物理開始ごとに1回。実機での電流・発熱・制動・停止応答と通信の確認は未実施。基板のモーター用テストボタンは全速動作し得るため開始スイッチに使わない。独立した物理電源遮断手段を確保する。[Cytron データシート](https://akizukidenshi.com/goodsaffix/MOTION-2350-PRO%20Datasheet.pdf)

## Windows での準備と検証

Git、Python 3.12 x64、PowerShell を使用。ルートで次を実行する。初回の依存取得にはネットワークが必要。仮想環境作成時に py がない場合は実在する Python 3.12 の絶対パスを指定する。

```powershell
. ./Tools/env.ps1
py -3.12 -m venv .venv
. ./Tools/env.ps1
python -m pip install -r requirements.txt
$env:OPENBLAS_NUM_THREADS='1'
$env:QT_QPA_PLATFORM='offscreen'
python -m pytest -q Tests
pio run -d Robot -e motion2350 -j 2
pio run -d Robot -e single -j 2
pio run -d Bridge -e xiao -j 2
python -m App.session --help
```

以後は各シェルで `. ./Tools/env.ps1` を実行。ホスト C++17 テストは CXX、g++、clang++、Windows の ziglang の順で選ぶ。Zig は初回にランタイムをコンパイルする。制御とログ互換性のみなら `python -m pytest -q Tests/test_firmware.py`。CI は Linux でホスト試験と3ビルドを実施する構成。ビルド結果は各プロジェクトの `.pio/build/<環境名>/` に置く。通常のビルド・テストに秘密鍵、実機、カメラは不要。

## 基板の割当と確認

[RP2350 仕様](https://www.raspberrypi.com/products/rp2350/)、[基板ピン図](https://akizukidenshi.com/goodsaffix/MOTION-2350-PRO%20Datasheet.pdf#page=5)、[ボタン例](https://www.cytron.io/tutorial/get-started-motion-2350-pro-arduinoide-press-the-buttons)、[RGB 例](https://github.com/CytronTechnologies/Cytron-MOTION-2350-PRO/blob/main/examples/circuitpython/rgb_led/rgb_led_example_2.py) と PlatformIO のボード定義を照合。配線と基板リビジョンは現物優先。

|資源|コード上の割当|実機確認|
|---|---|---|
|RP2350A|Cortex-M33、150 MHz、チップ SRAM 520 KiB、ビルド表示上限 512 KiB|Core1 は別 8 KiB スタック。静的使用量にヒープと実行時の高水位を加えて確認|
|駆動|左 M2 GP10/11 PWM5、右 M1 GP8/9 PWM4、10 kHz。GP12–15 は Low|左右極性、PWM ゼロ時の挙動、逆電流。電気的ブレーキは仮定しない|
|エンコーダ|左 GP18/19、右 GP16/17。PIO0 SM0/1、Edge・Substep 時は PIO1 SM0/1 も使用|A/B 電圧、符号、4逓倍、欠落、低速パルス間隔|
|外付け IMU|I2C0 GP0/1、400 kHz、0x68、MPU-6050 互換設定|型番、WHO_AM_I、向き、ODR と安定時間。未接続時は開始禁止|
|ライン|左 S0 から GP29/28/27/26。ADC0→3 の巡回から逆順に復元。DMA 1 ch、2面、変換間隔設定 32 µs|ADC3 の VIN SENSE ジャンパー競合を必ず確認。電圧は未測定。逐次読出しとの比較、整定、ノイズ、時刻差|
|サーボ|GP2/3/6/7、PWM1/3、50 Hz、既定無効|外部電源、共通 GND、機械端、干渉、反力、完了検知。逐次のみ|
|通信|UART1 Serial2 GP4 TX/GP5 RX、115200、XIAO Serial1 と交差接続|3.3 V 信号、共通 GND、BLE 名 MotionLab。競技時は XIAO も停止・取り外し|
|操作|GP20 開始・通常停止、GP21 割込み停止、GP23 RGB 2灯に PIO2 1 SM|押下は Low。実際の LED 色順、停止応答を確認|

## 初回立ち上げと停止

1. 駆動電源を切り、購入品の定格と配線を確認する。モーターの12 V 表示と24 V 表は矛盾している。62 mm 径、170 mm トレッド、422.4 count/rev、0.461 mm/count、ライン前方70 mm は設計値・仮説。購入品の電圧、電源保護、電流、温度を確認するまで出力を許可しない。拘束試験や瞬時逆転は行わない。
2. 署名用に `python Tools/keygen.py` を一度実行。秘密鍵 `.keys/operator.key` と公開鍵ヘッダー `Robot/include/device_key.h` は Git 対象外。秘密鍵のアクセス権とバックアップを管理する。同じ鍵で再実行すると公開鍵を再生成する。登録は公開鍵入り Robot を USB から書き込む。対象基板を1台ずつ確認し `pio run -d Robot -e motion2350 -t upload`、XIAO は `pio run -d Bridge -e xiao -t upload`。失効・紛失時は旧鍵を安全に隔離し、新規生成した公開鍵入りビルドを USB 登録する。無線による鍵変更はない。
3. 静止状態で起動。USB シリアル 115200 の `?` で状態と故障番号を読む。校正中は青、READY は緑、転送待ち・更新中は橙、取得中は水色、FAULT は赤の点滅回数で原因を示す。番号は [Fault 列挙](Robot/include/control.h) の Good=0 からの順。異常は電源を安全に切り、原因を点検してから本体をリセットする。復帰後も物理押下が必要。
4. `calibrate()` は停止中の Core0 でのみ実行。USB の `c` で再実行できる。新規ジャイロ400点の平均、分散、前後半の差、車輪静止を確認し、動けば窓を再取得。開始時の車輪カウント取得から最終判定まで2,500 ms未満を要求する。新規ジャイロ値の読取完了間隔（初回は校正開始から）が10 msを超えた場合や、他センサーの取得中に最新値が10 msを超えて古くなった場合は FAULT とする。取得完了時にも GP21 を確認する。失敗時は校正値と校正版を更新しない。診断の所要時間と再取得回数は直近の試行を示す。1秒以内は目標。診断の ready_ms は MCU 起動時刻基準。姿勢・車輪の走行原点は走行ごとに独立。校正品質・版はログ受信時に PC に保存する。
5. Passive で4個すべてを白地に置き `w`、黒地に置き `b`。各64点の平均・ばらつきを確認し、出力された参照値を [settings.h](Robot/include/settings.h) へ手動転記する。走行中の閾値更新はない。25 mm 幅のラインを横方向に走査し、中央2個の感度・極性、センサー高さ、実際の前方距離を確認する。
6. GP20 を解放してから押す。開始可能になってから解放を初めて読み取った時点を起点に、50 ms 以上の解放と新たな35 ms 以上の押下が必要。開始禁止中や、入力の読み取り間隔が10 msを超えたときは判定を取り消す。押し続けても開始しない場合は、通信処理などが終わってから一度解放し、再度押す。10 ms は実機で確認する暫定値で、走行中の停止判定には適用しない。走行中の新規押下で出力を50 ms でゼロへ下げ、車輪と角速度の静止を確認する。GP21 は独立して PWM をゼロにし、FAULT をラッチする。出力停止から機械停止までの距離は未測定。通常中断も学習成功に数えない。
7. Passive のまま車輪を複数回転して符号と counts/rev、既知の移動距離と左右回転から荷重時の mm/count とトレッドを測る。GP21、電源、IMU、モーター極性を検証し、人が承認した後だけ `powerVerified`、`enable`、`mode`、校正・ゲインを設定する。AutoFF は左右同時の正逆 Ramp/Step 計8回、後半4回は振幅90%。励振上限20%、通常上限30%。トレッドや安全上限を自動変更しない。

## 記録、評価、適用

```powershell
python -m App.session inspect
python -m App.session collect --board <16桁の機体ID> --profile passive01 --runs 1
python -m App.session collect --board <機体ID> --profile ff01 --runs 8 --conditions conditions.json
python -m App.session tune --board <機体ID> --profile track01 --plan plan.json
python -m App.session verify artifacts/models/<版> --board <機体ID> --logs Logs/<機体ID>/track01
```

山括弧の箇所を実際の値に置き換える。複数の MotionLab があるときは接続コマンドに `--address` を付ける。collect は現在のモードを記録する。各試験で確認済みの初期位置へ人が戻し、周囲を確認し、CLI の開始待ち表示を確認後に GP20 を押す。PC から開始・自動復帰はできない。安全異常時は再試験を止める。

collect の `--conditions` は任意。次の例の conditions の値だけを JSON ファイルに保存して指定する。路面、負荷、電池、測定日、タイヤなど既知の条件を記録し、条件が変われば profile を分ける。

tune は鍵登録済み Track の固定軌道、保存済み基準設定、起動校正の一致が前提。次はファイル形式の例。ID・ハッシュは inspect から、探索範囲と許容値は安全確認した試験条件から**事前に**決める。数値は実機の推奨値ではない。

```json
{
  "firmware": "<inspectのfirmware>",
  "config_sha256": "<inspectのconfig_sha256>",
  "conditions": {"calibration":"fixture01", "load":"A", "surface":"mat01", "day":"day01", "battery":"A"},
  "target_mm": 500, "target_deg": 0, "duration_s": 2,
  "tune": {"bounds":{"kpL":[0.001,0.002],"kpR":[0.001,0.002]}, "max_step":0.05, "budget":8, "method":"ei"},
  "limits": {"distance_error_mm":1, "angle_error_deg":0.3, "stop_speed":10, "stop_rate":3, "improvement":0.05},
  "save": false
}
```

* 物理 FF と固定制御を基準にする。AutoFF の同定値は候補であり、初回の設定は人が点検する。探索は同一群の1〜4変数。速度 PI、位置・姿勢、FF を分ける。安全範囲に対する変更割合 max_step は最大0.1、探索予算6〜30本は基準5本を含む。比較用の random は同じ予算で別プロファイルを使う。
* 送信は署名付きの全21係数。READ で照合してから再試験。選択後は基準と候補を5対交互に走行し、未使用の別5対で最終判定する。精度、飽和、時間中央値・P95、ペア改善率の95%区間を確認。判定不能・悪化時は基準へ戻す。save が true かつ全条件を通過した場合にのみ SAVE し保存世代と CRC を照合する。少数試行で99%成功や別日・別負荷への汎化を保証しない。
* カメラは任意。内部の距離・角度は車輪とジャイロの推定。横ずれ、空転量、絶対位置は外部測定なしでは不明。残差モデルと ILC は解析限定。走行中の学習や毎回の再ビルドは行わない。
* 探索・比較・最終試験で各走行の許容値を判定する。違反時は次の試走を要求せず基準への復元を試みる。機体異常は HALTED を優先する。各走行の `Logs/<board>/<profile>/analysis/run_*.json` で trial.internal の推定精度、metrics.phases の時間内訳と遷移、diagnostics の校正・欠落、proposal の候補を参照できる。取得できた項目だけを使う。

## 中断、復旧、共有

機体の電源断などで通常の再開ができず、PC に全量転送済みのログを救出したい場合は、次を実行する。

```powershell
python -m App.session recover --board <機体ID> --profile track01
```

対象は V2 の RECEIVE、ACK、EVALUATE で中断した記録。保存済みの bin、または全ブロックがそろった part から、機体の全体 CRC と走行情報を照合して `Logs/<board>/<profile>/recovered/` に bin・CSV・JSON を作成する。part の復旧には受信予定サイズを記録した新版の checkpoint が必要。未受信の行や機体 RAM にしかなかった記録は復元できない。

この操作は無線接続・ACK・試験再開・設定変更を行わない。元ファイルと checkpoint は保持する。復旧結果は点検用で、採用判定や新たな試行として登録しない。同じ起動のまま通常の受信を再開できる場合は元の collect または tune コマンドを使う。

通常受信を再開すると、ACK 送信前と評価前に対象走行の ID、機体、設定、軌道、保存内容を照合する。V2 で同じ走行の復旧コピーがある場合は、bin・CSV・JSON の全ファイルが通常受信と一致することも確認する。復旧中断で一部だけ欠けた場合は同じ recover コマンドを再実行できる。既存ファイルが異なる場合は上書きせず、両方を保全して原因を点検する。ACK の応答を失った場合も、機体側の受領済み ID を確認して試行の二重登録を防ぐ。

中断した tune を取り消す場合は `python -m App.session restore --board <機体ID> --profile track01 --plan plan.json` を使う。同一の起動・機体・プラン・保存世代で、保留ログがなく、現在値が既知の場合のみ基準設定に戻して読戻す。試走・採用は行わない。旧版の checkpoint は再開できない。原本を保全し、設定を点検後に新しい profile を使う。SAVE 直前には全原本から内部指標を再計算し、校正と試行順も照合する。

* 原本、CSV、メタデータ、checkpoint は `Logs/<board>/<profile>/`、SQLite と候補モデルは `Models/local/<board>/<profile>/`。CRC32、SHA-256、機体・起動・走行 ID、設定を照合し、保存済みファイルの検査後に ACK する。PC 停止や切断時は同じ機体・引数・プランで再実行する。別機体、別起動、異なる設定、破損時は上書きせず点検する。途中の無線設定は電源再投入で最後の保存設定へ戻る。機体 RAM にしかない未転送分は機体電源断で失われるため、未受信のまま電源を切らない。安全上の電源遮断を最優先する。
* HALTED は原因点検と再設定照合後に新しい profile を使う。RESTORED は基準への復元、SAVED は保存結果の照合済み。署名は書き込み要求に対するもので、無線の秘匿性や相手機体の暗号学的認証を保証しない。
* 小さい評価 JSON と manifest を `artifacts/models/<版>/` に出力する。verify は無線接続せず、--logs なしでも版・機体・設定と採用時の判定を照合できる。--logs 指定時は原本と条件を照合し、内部指標のある走行を再計算する。結果の recomputed_runs が再計算した件数。故障などで指標のない走行は原本照合に限る。共有前に個人情報を点検し、必要な数値モデルのみ版・出典とともに管理する。秘密鍵・大量原本は Git 対象外。ハッシュは真正性の保証にはならない。
* C++ 変更時だけ `python Tools/upload.py Robot/.pio/build/motion2350/firmware.bin --board <機体ID>`。登録鍵、対象、保留ログなし、停止中を確認する。START・各 DATA・END を署名し、機体で最終 SHA-256、再起動後にビルド ID と READY を確認する。中断・不一致時は再走行せず本体を点検し、必要なら既知の安全な版を USB で復旧する。別ビルドの設定スロットは取り込まない。
* OTA は同じアップローダーの実行中に限り、起動 ID、更新前の版、送信ファイル、転送位置を照合して通信切断から再開する。DATA の応答を失った場合はそのブロックの直前か直後のみ許容する。機体電源断や PC 再起動後は既存の転送を引き継がない。END の応答を失った後は再接続して起動 ID の変化、新しい版、READY を確認する。END のタイムアウト・応答破損時も完了命令は再送しない。保存領域エラーで停止した場合は、機体状態と容量を確認し、必要なら USB で復旧する。

## 周期と走行の比較

### 動作ごとの時間を確認する

新規の Track・Program 走行では `analysis/run_*.json` の `metrics.phases` を確認する。V2 のタイムスタンプを使い、開始前と走行後の待機は除く。

* `segments` は記録順の動作区間。同じ ID でも途中に待機や別動作があれば分ける。`phase_s` には低速、追従、制動、整定、保持、アーム待ち、通常停止に費やした秒数を記録する。低速は追従中に左右とも速度の絶対値が50 mm/s未満の時間。
* `joins` は前後の ID と次の動作までの待ち時間 `between_s` を示す。各区間の `seconds` と各接続の `between_s` の合計が `total_s`。出力飽和の `saturated_s` とサーボ並行時間の `concurrent_servo_s` は内数なので加算しない。
* 時間は各行から次の行までをその行の状態として集計する。`max_sample_gap_us` は記録行の最大間隔。待ち時間0は観測された待機がないことを表し、間引き中の短い停止は判定できない。`end_observed=false` は最後の動作の後に待機行がなく、最終行以降の時間が不明な場合。特に Program では外部計時も併用する。

### 同一コースの走行をまとめて比較する

Track または Program の collect 時に `--conditions conditions.json` を指定する。JSON にコースと校正版の識別子を含める。例は `{"route":"course-A","calibration":"fixture01","load":"A","surface":"mat01"}`。同じ条件で取得したフォルダをまとめて指定する。

```powershell
python -m App.routes Logs/<board>/route01 Logs/<board>/route02
```

COLLECTED と HALTED の記録を読み、原本・CSV と checkpoint を照合する。重複、原本破損、機体・条件・幾何設定・軌道の混在時は中止する。走行時間は原本から再集計するので旧解析キャッシュの更新は不要。

* ファームウェアと設定別に、記録済み試行数、失敗内訳、失敗率を表示する。異常停止・計測不良を失敗に含める。未取得の走行は集計できない。競技課題の成否は別途記録する。
* 正常な走行の観測時間を件数・中央値・P95・最大・母標準偏差で示す。区間の並び別に動作、位相、飽和、次動作までの待ちを比較する。全件失敗なら時間は null。unobserved_ends は終了後の待機行がない件数で、最終区間が短く見えることがある。自動採用には使わない。

### 制動・整定・保持の比較

App.routes の groups → sequences → segments → stops で braking（制動）、settling（整定）、holding（保持）を比較する。同じ区間でも位相が途切れたら別の期間として扱う。観測できた走行数が runs、期間数が windows、記録が1点だけの期間数が single_samples。観測のない位相は省略する。

* 左右輪別に速度の絶対値の最大 peak_abs_mm_s、期間の先頭から最も離れた距離 peak_excursion_mm、先頭と末尾の位置差の絶対値 abs_delta_mm を示す。指標ごとに各走行の最大値を1件として集計する。分布の n は有効走数。1点だけの期間や mm/count が無効な車輪の変位は集計せず、有効値がなければ null。
* 新規解析の phases → segments → stop_windows には各期間の先頭・末尾の時刻と車輪速度、符号付き変位 delta_mm も残す。既存の解析キャッシュは書き換えず、App.routes では V2 原本から再計算する。
* エンコーダから見た期間内の変位であり、間引きの前後や空転は観測できない。制動開始から完全停止までの距離、保持目標からの誤差、床面上の絶対位置は別途検証する。

### 旋回区間の比較

同じコマンドの groups → sequences → segments → yaw で区間別の分布を確認する。旧ログも V2 原本から再集計できる。新規解析では phases 内の各区間にも走行別の値を保存する。

* fresh_samples と stale_samples は新規のジャイロ値と前回値の再利用の件数。新規行だけから絶対角速度の最大値 peak_abs_dps を求める。新規行がなければ null。
* delta_deg は新規行の最初と最後の機体積算角の差（時計回りが正）。abs_delta_deg はその絶対値の分布。積算角には機体側で前回値を使った期間も含まれる。区間全体の実角度や目標誤差は別途確認する。
* reversals は ±1 deg/s 以内を除いた角速度の符号変化数。車輪の逆転回数とは異なる。acceleration_rms_dps2 は新規行間の角速度差を記録時刻差で割り、時間で重み付けした実効値（deg/s²）。計画した加減速とノイズも含むので、同じ軌道・記録周期で比較する。
* 新規行が2件未満の走行は角度差・反転・角加速度の分布から除き insufficient に数える。各分布の n は有効走数。間引きで見えない反転やピークは復元しない。

### 競技成否との照合

試験前に成功条件と試行数を決め、同じ基準で全走を判定する。判定基準の版も collect の conditions に含める。比較結果の sources から run と sha256 を転記し、成否を確認できた走行だけ outcomes.json に記録する。

```json
[{"run":"<走行UUID>","sha256":"<機体ログのSHA-256>","success":true}]
```

上記の比較コマンドに `--outcomes outcomes.json` を追加する。外部計時も併用できる。各グループの competition は競技の成功・失敗・未確認件数を示す。異常停止・計測不良は失敗として数え、成功指定は拒否する。正常ログでも課題に失敗したら false とする。従来の failure_rate はログ上の失敗率のまま。successful_timing は成功を確認した走行だけの時間分布で、未確認が多い場合は偏り得る。

未確認が残る場合、success_rate と success_lower95 は null。全件判定時の success_lower95 は同条件の独立試行を仮定した成功確率の片側95%信頼下限。例えば5走全勝でも約55%で、99%に届くには事前に計画した299走で全勝が必要。記録されなかった試行や結果を見て選んだ試行群から信頼性は保証できない。自動採用には使わない。

### 外部計時との照合

上のコマンドに `--timing timing.json` を付けると、外部で測った所要時間を照合する。まず引数なしの比較結果の各 groups 内の sources から run と sha256 を転記し、同じ走行で測った秒数を指定する。

```json
[
  {"run": "<走行UUID>", "sha256": "<機体ログのSHA-256>", "seconds": 12.34}
]
```

外部計時は走行の最初の動作開始から最終動作の終了までとし、ボタン操作や開始前の待機を含めない。計時方法と開始・終了の基準は全試行でそろえる。未測定の走行は配列から省く。ID 重複、対象外の走行、原本の不一致、正の有限値でない秒数は拒否する。

正常走行のうち照合できた件数を external_pairs、未測定件数を missing_external に示す。external_minus_observed_s は外部秒数からログの観測秒数を引いた差、absolute_difference_s はその絶対値の分布。失敗走行は時間比較から外し、失敗率には含める。差には計時方法や記録周期による誤差も含まれる。ログの末尾を自動補正したり、学習や採用に流用したりしない。

`by_end.observed` は最後の動作後に待機行を記録した走行、`by_end.unobserved` は最終行も動作中だった走行を集計する。機械的な停止を証明する区分ではない。最終行だけが動作中で計測区間がないログは、所要時間を0秒にせず評価を拒否する。

各区分で `external_coverage` は外部計時のある正常走行の割合。正常走行がなければ null、正常走行があって計時がなければ0。外部時間と同じ走行だけのログ時間は `paired_observed_s` で確認する。個別の差は `sources` 内の `external_minus_observed_s` にあり、未測定や失敗の場合は null になる。

### 単コア・デュアルコアと物理 FF の比較

単コアとデュアルコアを別々の profile で collect し、同じ空でない `--conditions conditions.json` を指定する。次のコマンドは無線通信を行わない。

```powershell
python -m App.benchmark --single Logs/<board>/single01/<run>.json --dual Logs/<board>/dual01/<run>.json
python -m App.learning.holdout --models Models/local/<board>/ff01 --version <20桁の版> --output Logs/<board>/evaluation.json Logs/<board>/ff02
```

benchmark は両方の機体ログと既定のビルド済み firmware.bin を照合する。保存したバイナリは `--single-image` と `--dual-image` で指定できる。各画像のコア構成が指定と一致し、両者の source_id が同じ場合に比較する。構成情報のない旧版は比較中止となるため、同じソースから両構成をビルドして再計測する。source_id は Robot/identity.py がビルドフラグ追加前に算出する。外部ライブラリやツールチェーンの一致、真正性は保証しない。

集計値の差はデュアルコアから単コアを引いた値。終了コード0は両方の目標達成、1は未達または診断不足、2は比較中止。間引き行から全周期の P99.9 を補完しない。

holdout は学習元とは別の起動・セッションで取得した AutoFF 8走を1組として、固定した物理 FF の出力予測誤差を左右・方向・条件別に集計する。末尾に評価用フォルダを複数指定できる。日付や荷重は各 collect で記録する。再学習や機体への書込みは行わず、閉ループ走行の改善は別に評価する。

新規モデルの training_bounds は学習4走だけから左右輪・前後進別に求めた符号付き速度（mm/s）と加速度（mm/s²）の最小・最大値。指令と逆向きのサンプルは範囲算出から除く。独立評価の coverage は両軸が境界を含む範囲内なら inside、それ以外は outside に分ける。走行別に件数と誤差、セッション・条件別に該当走数と走行単位の RMSE 分布を示す。同じ走行が両群に入る場合がある。該当なしの誤差、旧モデルの coverage は null。範囲内でも速度と加速度の組合せが既知とは限らず、採用や自動反映には使わない。

Core0 が入力取得、推定、追従、制動、出力を担当する。Core1 は事前計画、固定長キュー消費、停止中の UART、設定・OTA を担当する。単コア比較用の single は同じピンと制御ロジックを使う。両版とも Passive の READY で USB から `t` を送り、次の物理押下で120秒間記録する。通常は6秒。各版で同じセンサー・配線・負荷を使い、期限超過、欠落、実行時間 P99.9、最大、左右速度推定遅延を比較する。目標は1 ms 周期、超過・欠落ゼロ、P99.9 が500 µs以下、最大1000 µs未満。受動試験後に制御・サーボ負荷時も測る。

V2 は32 B ヘッダーと56 B 行、Program はライン情報を含め68 B 行。Track は1 ms間隔で最大8000行（448032 B）、Program は20 ms間隔で最大6000行（408032 B）。制御周期は共に1 ms。V1 の48 B 行も読める。区間別の低速・制動・整定・保持・アーム待ちを重複なく集計する。間引き区間内のイベント時刻は推定値。

[program.h](Robot/include/program.h) で競技手順を書く。連続区間は直前動作の直後に `pass()`、精密停止は `stop()`、短い整定は `quick()`、限時保持は `hold({秒, kp, kd, cap})`。spin は停止接続とし、無効な通過を開始前に拒否する。tlineL/R は指定回数目の対象分岐または横線を検出後、前方距離と検出遅延、停止オフセットを考慮した車軸位置を狙う。T字と十字の確定分類はしない。後進は通常走行だけ。競技は検証済み設定をソースに固定し Program、wireless=false、XIAO 停止、PC なしで物理開始する。2027年公式規則公開後に国内条件を再確認する。
