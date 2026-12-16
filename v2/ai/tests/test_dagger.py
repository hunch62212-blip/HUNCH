from ai.dagger import dagger


def test_dagger_success_rate_not_worse_after_round(tmp_path):
    rates = dagger(rounds=1, seeds_per_round=4, level=0, ckpt=str(tmp_path / "dagger.pt"), epochs=15, max_steps=4000)
    assert len(rates) == 2 and all(0.0 <= r <= 1.0 for r in rates)
    assert rates[-1] >= rates[0] - 1e-9
    assert (tmp_path / "dagger.pt").exists() and (tmp_path / "dagger.bin").exists()
