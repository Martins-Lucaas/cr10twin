"""Os testes rodam num domínio ROS só deles: nada chega à célula, ao CR10 ou à
mão que estiverem ligados."""

import os

os.environ['ROS_DOMAIN_ID'] = str(215 + os.getpid() % 17)
