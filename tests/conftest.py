"""Generate the hands in a new cache directory for each test session.

The vendor files of a commit do not change, so the new cache directory links to the vendor
downloads of the user's cache, and a session downloads only the files that are not there.
"""
import os

import pytest

from lite_description.workflow import hand


@pytest.fixture(autouse=True, scope="session")
def cache_dir(tmp_path_factory):
    vendor = hand.cache_dir() / "vendor"
    vendor.mkdir(parents=True, exist_ok=True)
    os.environ["XDG_CACHE_HOME"] = str(tmp_path_factory.mktemp("cache"))
    hand.cache_dir().mkdir(parents=True)
    (hand.cache_dir() / "vendor").symlink_to(vendor)
