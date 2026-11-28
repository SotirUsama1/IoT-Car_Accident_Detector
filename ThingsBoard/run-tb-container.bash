!#/bin/bash

# Run on the Server machine not the RPI

# 1. Create persistent data/log directories and assign ThingsBoard container UID (799)
mkdir -p ~/.mytb-data ~/.mytb-logs
sudo chown -R 799:799 ~/.mytb-data ~/.mytb-logs

# 2. Launch ThingsBoard Community Edition (with built-in PostgreSQL)
docker run -d --name mytb --restart always \
  -p 8080:9090 \
  -p 1883:1883 \
  -p 7070:7070 \
  -v ~/.mytb-data:/data \
  -v ~/.mytb-logs:/var/log/thingsboard \
  thingsboard/tb-postgres