# VM Setup

1. sudo apt update
2. sudo apt install socat
3. sudo apt-get install curl zip unzip tar
4. sudo apt install build-essential cmake git ninja-build
5. sudo apt install -y pkg-config
6. sudo apt install autoconf autoconf-archive automake libtool
7. sudo apt install libmodbus-dev

# RS485 Virtual Ports
1. socat PTY,link=/tmp/dev1,raw,echo=0 PTY,link=/tmp/dev1_sim,raw,echo=0
2. socat PTY,link=/tmp/dev2,raw,echo=0 PTY,link=/tmp/dev2_sim,raw,echo=0
3. socat PTY,link=/tmp/dev3,raw,echo=0 PTY,link=/tmp/dev3_sim,raw,echo=0

# Clon github repo on VM
1. ssh-keygen -t ed25519 -C "kunalmitra00@gmail.com"
2. cat ~/.ssh/id_ed25519.pub - add output to github SSH Keys
3. ssh -T git@github.com
4. git clone git@github.com:kunalmitra10/powertrace-sil.git

# Systemd Services (persistent virtual ports)
```bash
sudo cp socat_virtual_ports/*.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now socat-dev1 socat-dev2 socat-dev3
sudo systemctl restart socat-dev1.service socat-dev2.service socat-dev3.service
```

# Ethernet - virtual ports not needed

# libmodbus patch
1. sudo sed -i 's/^# deb-src/deb-src/' /etc/apt/sources.list
2. sudo apt update
3. sudo apt-get source libmodbus
4. cd libmodbus-3.1.6/src
5. sudo sed -i 's/if (req\[0\] != rsp\[0\] && req\[0\] != MODBUS_BROADCAST_ADDRESS)/if (req[0] != rsp[0])/' modbus-rtu.c
6. sudo sed -i 's/if (slave != ctx->slave && slave != MODBUS_BROADCAST_ADDRESS)/if (slave != ctx->slave)/' modbus-rtu.c
7. sudo sed -i 's/(ctx->backend->backend_type == _MODBUS_BACKEND_TYPE_RTU &&\n.*slave == MODBUS_BROADCAST_ADDRESS) ? 0 : send_msg(ctx, rsp, rsp_length)/send_msg(ctx, rsp, rsp_length)/' ~/libmodbus-3.1.6/src/modbus.c
8. cd ..
9. sudo chown -R ubuntu:ubuntu ~/libmodbus-3.1.6
10. ./autogen.sh
11. ./configure --prefix=/usr/local
12. make -j$(nproc)
13. sudo make install
14. sudo ldconfig
