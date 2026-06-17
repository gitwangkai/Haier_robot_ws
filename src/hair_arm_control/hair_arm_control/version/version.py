# version.py
from datetime import datetime

__version__ = "2.0.0"  # 版本号，格式为主版本.次版本.修订号
__build_time__ = datetime.now().strftime("%Y%m%d_%H%M%S")  # 构建时间实时生成