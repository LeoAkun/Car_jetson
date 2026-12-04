"""The final /ecu publisher boundary must be atomically exclusive."""

import os

import pytest

from cmdvel_2_ecu.convert import (
    EcuPublisherLockBusy,
    acquire_ecu_publisher_lock,
    release_ecu_publisher_lock,
)


def test_second_lock_owner_is_rejected_before_release(tmp_path):
    path = str(tmp_path / 'ecu.lock')
    first = acquire_ecu_publisher_lock(path)
    try:
        with pytest.raises(EcuPublisherLockBusy):
            acquire_ecu_publisher_lock(path)
    finally:
        release_ecu_publisher_lock(first)


def test_existing_unlocked_file_does_not_block_start(tmp_path):
    path = tmp_path / 'ecu.lock'
    path.write_text('pid=stale\n', encoding='utf-8')

    fd = acquire_ecu_publisher_lock(str(path))
    try:
        assert path.exists()
        assert path.read_text(encoding='utf-8') == f'pid={os.getpid()}\n'
    finally:
        release_ecu_publisher_lock(fd)

    assert path.exists()


def test_lock_can_be_reacquired_immediately_after_close(tmp_path):
    path = str(tmp_path / 'ecu.lock')
    first = acquire_ecu_publisher_lock(path)
    release_ecu_publisher_lock(first)
    second = acquire_ecu_publisher_lock(path)
    release_ecu_publisher_lock(second)
