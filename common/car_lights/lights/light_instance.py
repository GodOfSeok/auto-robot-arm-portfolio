"""같은 컨테이너에서 불빛 노드를 중복 실행하지 않도록 잠근다."""
import errno
import tempfile
from pathlib import Path


def acquire_instance(name):
    # 파이의 Linux에서 제공하는 파일 잠금. 프로세스가 죽어도 운영체제가 해제한다.
    import fcntl
    handle = (Path(tempfile.gettempdir()) / f'auto-robot-arm-{name}.lock').open('a')
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as exc:
        handle.close()
        if exc.errno in (errno.EACCES, errno.EAGAIN):
            print(f'[불빛] {name} 이미 실행 중 → 중복 실행 건너뜀', flush=True)
            return None
        raise
    return handle
