"""Check cache discounts, incomplete capture and explicit provider pricing."""

import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from codesign.coding.cli import parse_args
from codesign.coding.evaluation.cost import estimate_token_cost


def captured_usage(**overrides):
    counts = {
        "input_tokens": 1_000_000, "cached_input_tokens": 800_000,
        "output_tokens": 100_000, "reasoning_output_tokens": 60_000,
    }
    counts.update(overrides)
    return {**counts, "coverage_complete": True, "observed_completed_turns": counts}


class TokenCostTests(unittest.TestCase):
    def test_cached_input_discount_and_reasoning_not_charged_twice(self):
        cost = estimate_token_cost(captured_usage(), "gpt-6.1-sol")
        self.assertEqual(cost["cost_usd"], {
            "input_tokens": 0.4, "cached_input_tokens": 0.08, "output_tokens": 1.0, "total": 1.48,
        })
        self.assertEqual(cost["observed_completed_turns_cost_usd"], cost["cost_usd"])
        self.assertEqual(cost["currency"], "USD")
        self.assertEqual(cost["pricing_as_of"], "2026-11-07")

    def test_reasoning_count_is_optional_but_cache_count_is_required(self):
        cost = estimate_token_cost(captured_usage(reasoning_output_tokens=None), "gpt-6.1-sol")
        self.assertEqual(cost["cost_usd"]["total"], 1.48)
        for overrides in (
            {"cached_input_tokens": None}, {"cached_input_tokens": 1_000_001},
            {"input_tokens": None}, {"output_tokens": -1},
        ):
            with self.subTest(overrides=overrides):
                cost = estimate_token_cost(captured_usage(**overrides), "gpt-6.1-sol")
                self.assertIsNone(cost["cost_usd"]["total"])

    def test_incomplete_capture_retains_only_observed_estimate(self):
        usage = captured_usage()
        usage["coverage_complete"] = False
        cost = estimate_token_cost(usage, "gpt-6.1-sol")
        self.assertIsNone(cost["cost_usd"]["total"])
        self.assertEqual(cost["observed_completed_turns_cost_usd"]["total"], 1.48)

    def test_unknown_model_requires_rates_and_overrides_replace_defaults(self):
        for model in ("custom-provider-model", "gpt-6.1-sol"):
            with self.subTest(model=model):
                cost = estimate_token_cost(captured_usage(), model, (4, 0.2, 20))
                self.assertEqual(cost["cost_usd"]["total"], 2.96)
                self.assertEqual(cost["pricing_source"], "configured")
                self.assertIsNone(cost["pricing_as_of"])
        cost = estimate_token_cost(captured_usage(), "unknown-model")
        self.assertIsNone(cost["cost_usd"]["total"])
        self.assertIsNone(cost["rates_per_million_tokens"])
        self.assertIn("--token-prices", cost["note"])

    def test_zero_rates_and_zero_usage_produce_zero_cost(self):
        self.assertEqual(
            estimate_token_cost(captured_usage(), "custom", (0, 0, 0))["cost_usd"]["total"], 0,
        )
        self.assertEqual(estimate_token_cost(captured_usage(
            input_tokens=0, cached_input_tokens=0, output_tokens=0,
        ), "gpt-6.1-sol")["cost_usd"]["total"], 0)

    def test_cli_accepts_provider_rates_and_rejects_invalid_rates(self):
        with tempfile.TemporaryDirectory() as temporary:
            args = [
                "--suite", "suite01-easy-1", "--layout", "layout01", "--style", "style01",
                "--model", "custom", "--output", str(Path(temporary) / "run"),
            ]
            self.assertIsNone(parse_args(args).token_prices)
            self.assertEqual(parse_args(args + ["--token-prices", "2", "0.1", "10"]).token_prices,
                             (2, 0.1, 10))
            for prices in (("-1", "0", "1"), ("nan", "0", "1"), ("1", "inf", "1"), ("1", "2")):
                with self.subTest(prices=prices), patch("sys.stderr", new=io.StringIO()):
                    with self.assertRaises(SystemExit) as error:
                        parse_args(args + ["--token-prices", *prices])
                    self.assertEqual(error.exception.code, 2)
