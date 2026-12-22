from scripts.lio_to_tum import parse_nanoseconds


def test_step1_timestamp_rounds_to_nearest_nanosecond():
    assert parse_nanoseconds("128007970059.99998474") == 128_007_970_060


def test_timestamp_preserves_whole_nanoseconds():
    assert parse_nanoseconds("1700000000000000001") == 1_700_000_000_000_000_001
