"""Bilingual (English and Japanese) messages for so101-dex1.

Language: set_language("en" | "ja" | "auto"). "auto" reads SO101_DEX1_LANG, DEX1_LANG,
then LC_ALL / LC_MESSAGES / LANG; anything that does not start with "ja" is English.
Calling set_language() also synchronizes dex1_rs485.i18n so preflight, auto-zero,
and motion safety messages match the chosen language.
"""
from __future__ import annotations

import os

from dex1_rs485.i18n import set_language as _set_dex1_language

LANGUAGES = ("en", "ja")
_lang = "en"

CATALOG: dict[str, tuple[str, str]] = {
    "uncalibrated": (
        "the hand reads {q:.3f} rad, outside the expected range; calibrate it first",
        "ハンドの位置が {q:.3f} rad で、想定の範囲外です。先に校正してください",
    ),
    "misses": (
        "{n} missed replies in a row",
        "返信が {n} 回続けてありませんでした",
    ),
    "input_closed": (
        "\ninput closed during the preflight; nothing was moved",
        "\nプリフライト中に入力が閉じました。ハンドは動かしていません",
    ),
    "zero_done": (
        "auto zero done: the closed stop is now 0 rad (it was {zero:.3f} rad in the hand's own angle; travelled {travel:.3f} rad). Kept until you disconnect",
        "自動ゼロが完了しました: 閉じ側の停止位置を 0 rad に設定しました（ハンド自身の角度は {zero:.3f} rad、移動量は {travel:.3f} rad）。切断するまで有効です",
    ),
    "zero_failed": (
        "auto zero stopped: {reason}",
        "自動ゼロを中止しました: {reason}",
    ),
    "refused": (
        "refused: {e}",
        "実行を中止しました: {e}",
    ),
    "error": (
        "error: {e}",
        "エラー: {e}",
    ),
    "teleop_need_terminal": (
        "teleop runs the preflight first, which asks a person to look at the hand, so it needs an interactive "
        "terminal (stdin is not a terminal). Nothing was sent.",
        "teleop は先にプリフライトを行い、人がハンドを目視確認して応答する必要があるため、対話端末が必要です（stdin が端末ではありません）。"
        "何も送信していません。",
    ),
    "teleop_start": (
        "teleop running ({rate:g} Hz, strength {strength:g}%, arm={arm}; Ctrl-C to stop)",
        "teleop 実行中（{rate:g} Hz、強さ {strength:g}%、arm={arm}。Ctrl-C で停止）",
    ),
    "teleop_done": (
        "teleop stopped after {ticks} ticks (braked)",
        "teleop 終了（{ticks} ステップ、BRAKE 済み）",
    ),
    "teleop_aborted": (
        "teleop STOPPED: {reason} (braked)",
        "teleop 異常停止: {reason}（BRAKE 済み）",
    ),
    "teleop_no_leader_sim": (
        "no --leader-port given with --no-arm; using simulated leader input for the gripper",
        "--no-arm で --leader-port が未指定のため、グリッパー入力にシミュレート済みリーダーを使用します",
    ),
}


def resolve(lang: str) -> str:
    if lang in LANGUAGES:
        return lang
    if lang != "auto":
        raise ValueError(f"unknown language {lang!r} (en, ja or auto)")
    for var in ("SO101_DEX1_LANG", "DEX1_LANG", "LC_ALL", "LC_MESSAGES", "LANG"):
        value = os.environ.get(var, "")
        if value:
            return "ja" if value.lower().startswith("ja") else "en"
    return "en"


def set_language(lang: str) -> str:
    global _lang
    resolved = resolve(lang)
    _lang = resolved
    _set_dex1_language(resolved)
    return _lang


def language() -> str:
    return _lang


def t(key: str, **kw: object) -> str:
    en, ja = CATALOG[key]
    return (ja if _lang == "ja" and ja else en).format(**kw)
