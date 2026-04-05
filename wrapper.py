import os
import sys

# 在导入模块前添加当前包目录到 Python 路径
current_dir = os.path.dirname(os.path.realpath(__file__))
if current_dir not in sys.path:
    sys.path.insert(0, current_dir)

# 现在导入不会出错
from python_pkg.main import main

if __name__ == '__main__':
    main() 