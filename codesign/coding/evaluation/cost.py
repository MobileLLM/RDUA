"""Estimate inference cost from captured usage and explicit or published rates."""

from __future__ import annotations

from decimal import Decimal
from typing import Any


# Standard speed, short context; USD per million (input, cached input, output).
# Snapshot of https://developers.openai.com/api/docs/pricing on 2026-11-07.
REFERENCE_PRICES = {
    "gpt-6-astra": (10.0, 1.0, 50.0),
    "gpt-6.1-sol": (2.0, 0.1, 10.0),
    "gpt-6.1-terra": (1.0, 0.05, 5.0),
    "gpt-6-luna": (0.1, 0.01, 0.5),
}
PRICE_FIELDS = ("input_tokens", "cached_input_tokens", "output_tokens")


def estimate_token_cost(
    usage: dict[str, Any], model: str, prices: tuple[float, float, float] | None = None,
) -> dict[str, Any]:
    """Keep full-session and observed costs separate, matching token coverage."""
    custom = prices is not None
    rates = prices if custom else REFERENCE_PRICES.get(model)
    note = (
        "Estimate using configured rates."
        if custom else
        "Estimate using published standard-speed, short-context rates as of 2026-11-07; "
        "provider charges, service tiers, long context and cache-write fees may differ."
    )

    def calculate(counts: dict[str, Any]) -> dict[str, float | None]:
        result = {name: None for name in (*PRICE_FIELDS, "total")}
        if rates is None:
            return result
        tokens = [counts.get(name) for name in PRICE_FIELDS]
        if any(type(value) is not int or value < 0 for value in tokens):
            return result
        inputs, cached, outputs = tokens
        if cached > inputs:
            return result
        amounts = [
            Decimal(count) * Decimal(str(rate)) / 1_000_000
            for count, rate in zip((inputs - cached, cached, outputs), rates)
        ]
        return dict(zip((*PRICE_FIELDS, "total"), map(float, (*amounts, sum(amounts)))))

    costs = calculate(usage if usage["coverage_complete"] else {})
    if rates is None:
        note = "No reference prices for this model; supply --token-prices INPUT CACHED_INPUT OUTPUT."
    elif not usage["coverage_complete"]:
        note += " Full-session cost unavailable: invocation or event capture is incomplete."
    elif costs["total"] is None:
        note += " Cost unavailable: input, cached-input or output counts are missing or inconsistent."
    return {
        "currency": "USD", "model": model, "estimated": True,
        "pricing_source": "configured" if custom else "https://developers.openai.com/api/docs/pricing",
        "pricing_as_of": None if custom else "2026-11-07",
        "rates_per_million_tokens": dict(zip(PRICE_FIELDS, rates)) if rates is not None else None,
        "coverage_complete": usage["coverage_complete"], "cost_usd": costs,
        "observed_completed_turns_cost_usd": calculate(usage["observed_completed_turns"]),
        "note": note,
    }
