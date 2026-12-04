# 3DModel/Case — ケースのスクリプト

## ファイル

| ファイル | 中身 |
|---|---|
| `b11_common.py` | どのバージョンも使う共通の部品: 実物の寸法 (キーボードの輪郭・ドングル)、実物モデル、形の部品、当たりの確認 `fit_check()`。単体では動かさない |
| `b11pro_case_v1_bento.py` | V1「お弁当箱」型: 箱にキーボードを上から入れ、ふたをかぶせる。ドングルは箱の中の凹みに寝かせる |
| `b11pro_case_v2_tateire.py` | V2「縦入れ」型: ふたのない袋に、上の短い辺からキーボードを差し込む。ドングルは横の USB の口に差す。入口の左に最大 25mm のくさび形のすき間が残るので、形としては V3 のほうがよい |
| `b11pro_case_v3_yokoire.py` | V3「横入れ」型: ふたのない袋に、右の長い曲線の辺からキーボードを差し込む。凹みがキーボードの形にほぼ沿う。ドングルは左上の上の面の USB の口に差す (左上の角を 4.8mm の段に削り、段の面から 4.5mm 出してつまめるようにする。外形の線からは出ない)。左の詰まった所に、折りたたんだ USB ケーブルを押し込む凹み (口にふち付き) がある。180mm 角のプリンタ用にハーフ版 (`Half_A` / `Half_B`) も出す |
| `B11_V1_Bento_*.stl` / `B11_V2_Tateire_*.stl` / `B11_V3_Yokoire_*.stl` | `--export` で出した STL (スクリプトを変えたら出し直してコミットする) |
| `FitCheck/` | `--fit` の出力 (断面図 `v1_bento.png` など)。git には入れない |

- 実物モデル: `keyboard_shape()` (折りたたんだキーボード)、`dongle_shape()` (ドングル)。各バージョンでケースと同じ座標に置いた形。
  実物の寸法を直すときは `b11_common.py` だけを直す (全バージョンに効く)。
- キーボードの輪郭 `KB_OUTLINE` は `ActualPhotos/b11pro_folded_bottom_with_receiver.png` から取り、外接 196.3 x 143 に合わせた値。
- 座標: キーボードの外接長方形が X 0〜143、Y 0〜196.3 (写真の上が +Y)。Z はバージョンごと (どちらも Z 0 がケースの下の外の面)。
  ロゴの面を上にして入れる (裏返すと形が鏡写しになり入らない)。
- 新しいバージョンは `b11pro_case_v<番号>_<呼び名>.py`、STL は `B11_V<番号>_<呼び名>_*.stl`。`b11_common` を import して作る。

## コマンド (このフォルダで)

```
uv run b11pro_case_v2_tateire.py                                    # OCP CAD Viewer に表示 (実物モデルも一緒に出る)
uv run b11pro_case_v2_tateire.py --export --no-show                 # STL を出す
uv run --with matplotlib b11pro_case_v2_tateire.py --fit --no-show  # 当たりの確認 (数値 + FitCheck/v2_tateire.png)
```

V1 も同じ (`b11pro_case_v1_bento.py`)。Windows のシェルでは日本語の出力が化けるので、`PYTHONIOENCODING=utf-8` を付けて動かす。

## ケースを作ったら・変えたら

**必ず実物モデルを置いて当たりを確かめる。** 手順は `.claude/skills/case-fit-check/SKILL.md`。
- 差し込む形 (V2・V3) は、入れる途中の位置でも当たらないか (`fit_check()` の `paths`) を見る。
- わざと当てる所 (V2・V3 の抜け止めの山、きつめの USB の口) は、当たりの数値でなく「押す量」「すき間の下限」で見る。
- 新しく入れる物 (ケーブルなど) を足したら、その実物モデルを `b11_common.py` に作り、`fit()` の `things` に足す。
