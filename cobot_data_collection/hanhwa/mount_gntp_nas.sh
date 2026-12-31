
#!/bin/bash

DEFAULT_NAS_IP="192.168.10.20"
NAS_SHARE="SD Tech_대용량파일_동기화금지"
NAS_BASE_PATH="1-1세부_로봇 데이터"

MOUNT_PATH="/mnt/nas/cctv"
SMB_VERSION="2.0"

# 기존 상위 경로 마운트 확인
if mountpoint -q /mnt/nas; then
    echo "[ERROR] 기존 /mnt/nas 마운트를 먼저 해제해주세요."
    exit 1
fi

# 마운트 여부 확인
if mountpoint -q "$MOUNT_PATH"; then
    echo "[INFO] 이미 마운트되어 있습니다."
    findmnt "$MOUNT_PATH"
    exit 0
fi

# NAS IP 입력
read -rp "NAS IP [$DEFAULT_NAS_IP]: " NAS_IP
NAS_IP="${NAS_IP:-$DEFAULT_NAS_IP}"

# NAS 사용자 계정 입력
read -rp "NAS Username: " NAS_USER

if [ -z "$NAS_USER" ]; then
    echo "[ERROR] 사용자 계정을 입력해주세요."
    exit 1
fi

# NAS 저장 폴더 입력
read -rp "NAS Folder Name: " NAS_FOLDER

if [[ -z "$NAS_FOLDER" || "$NAS_FOLDER" == */* || "$NAS_FOLDER" == *\\* || "$NAS_FOLDER" == "." || "$NAS_FOLDER" == ".." ]]; then
    echo "[ERROR] 올바른 폴더명을 입력해주세요."
    exit 1
fi

# NAS 전체 경로 구성
NAS_SUB_PATH="$NAS_BASE_PATH/raw/$NAS_FOLDER"
# NAS_PATH="//$NAS_IP/$NAS_SHARE/$NAS_SUB_PATH"
NAS_PATH="//$NAS_IP/$NAS_SUB_PATH"

# 마운트 디렉터리 생성
sudo mkdir -p "$MOUNT_PATH" || exit 1

# NAS 연결 정보 출력
echo "========================================"
echo "NAS IP       : $NAS_IP"
echo "NAS User     : $NAS_USER"
echo "NAS Folder   : $NAS_FOLDER"
echo "NAS Path     : $NAS_PATH"
echo "Mount Path   : $MOUNT_PATH"
echo "========================================"

# NAS 마운트
echo "[INFO] NAS 마운트 시도..."

if sudo mount -t cifs "$NAS_PATH" "$MOUNT_PATH" \
    -o "username=$NAS_USER,vers=$SMB_VERSION,iocharset=utf8,uid=$(id -u),gid=$(id -g)"; then

    echo "[SUCCESS] NAS 마운트 성공"
    findmnt "$MOUNT_PATH"
    df -h "$MOUNT_PATH"

else
    echo "[ERROR] NAS 마운트 실패"
    exit 1
fi

A
A
A
B
B
B
B
B
B
B
B
B
B
A
A
A
A
A
A
A
A
A

