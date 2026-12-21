"""Real-instrument vario presets: documented, and ordered by lag as the theory says."""
from thermalcore import analytic, load
from thermalcore.params import load_all


def test_real_instruments_cite_sources_and_assumptions():
    real = {k: v for k, v in load_all()["vario"].items() if "sources" in v}
    assert len(real) >= 10
    for pid, v in real.items():
        assert v["sources"] and all(s["url"].startswith("https://") for s in v["sources"]), pid
        assert v.get("assumed"), pid


def test_reichmann_phase_follows_published_time_constants():
    th, gl, p = load("thermal", "mvp_gauss_ring"), load("glider", "ls1f_360kg"), load("pilot", "reichmann_default")
    dpsi = {vid: analytic.predict_technique(th, gl, load("vario", vid), p)["dpsi_deg"]
            for vid in ("larus", "ilec_sn10_filtered", "lxnav_s8x", "winter_5stvm5")}
    assert dpsi["larus"] < dpsi["ilec_sn10_filtered"] < dpsi["lxnav_s8x"] < dpsi["winter_5stvm5"] < 90
