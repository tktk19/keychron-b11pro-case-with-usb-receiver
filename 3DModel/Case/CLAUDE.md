# 3DModel/Case — ケースのスクリプト

## ファイル

- `b11pro_case.py` — ケース本体・ふた・試し刷りを作る build123d スクリプト。
  - 実物モデル: `keyboard_shape()` (折りたたんだキーボード)、`dongle_shape()` (ドングル)。ケースと同じ座標に置いた形。
  - キーボードの輪郭 `KB_OUTLINE` は `ActualPhotos/b11pro_folded_bottom_with_receiver.png` から取り、外接 196.3 x 143 に合わせた値。
  - 座標: キーボードの外接長方形が X 0〜143、Y 0〜196.3 (写真の上が +Y)。Z 0 がケースの底の外の面。ロゴの面を上にして入れる。
- `B11_*.stl` — `--export` で出した STL (スクリプトを変えたら出し直してコミットする)。
- `FitCheck/` — `--fit` の出力 (断面図)。git には入れない。

## コマンド

```
uv run b11pro_case.py                                  # OCP CAD Viewer に表示 (実物モデルも一緒に出る)
uv run b11pro_case.py --export --no-show               # STL を出す
uv run --with matplotlib b11pro_case.py --fit --no-show  # 当たりの確認 (数値 + FitCheck/fit_check.png)
```

Windows のシェルでは日本語の出力が化けるので、`PYTHONIOENCODING=utf-8` を付けて動かす。

## ケースを作ったら・変えたら

**必ず実物モデルを置いて当たりを確かめる。** 手順は `.claude/skills/case-fit-check/SKILL.md`。
新しく入れる物 (ケーブルなど) を足したら、その実物モデル (`xxx_shape()`) を作り、`fit_check()` の `things` に足す。
