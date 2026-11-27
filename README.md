# ARLISS2026_Noah'sArk_CanSat用のプログラムの避難先Gitです
picoやzero2が壊れたときに使えるようにバックアップとしてフォルダをアップロードしています｡

# CanSat構成
pico側でIMU,GNSS,気圧､モータ､IM920sl､SDカードコネクタ を使用  
zero2側でIMX500,LiDAR を使用

- pico側の基本動作ではIMU､GPSを活用したモータ走行 を行う｡
- zero2w側ではゴール近辺似でIMX00を使用したゴール前走行､2DLiDARとサーボを用いた3Dモデル作成､ARLISS New Goalに対する0ｍゴール を行う

# 基本構成
- pico prog : raspberrypi pico 2w で使用するプログラム
- zero2 prog :raspberrypi zero2 w 側のプログラム
- センサのテストとして使うプロうグラム
