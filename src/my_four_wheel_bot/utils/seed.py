# utils/seed.py
import os
import random
import numpy as np
import torch

def set_global_seed(seed:int, deterministic_torch:bool = True):
    # 注意：PYTHONHASHSEED 只在解释器启动时读取，进程内赋值无效。
    # 实际由 start_train_rl.sh 在启动 python3 前 export PYTHONHASHSEED=$SEED。

    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)

    if deterministic_torch:
        os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG",":4096:8")
        torch.backends.cudnn.deterministic = True
        torch.backends.cudnn.benchmark = False
        try:
            torch.use_deterministic_algorithms(True)
        except Exception as e:
            print(f"[WARN] torch deterministic_torch algorithms not fully enable: {e}")
