#!/usr/bin/env bash
# git_sync.sh — 提交并推送，GitHub IP 不通时自动切换到可达 IP 重试。
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE"
IPS="20.205.243.166 140.82.112.3 140.82.114.3"

msg="${1:-auto: project sync}"
if [ -n "$(git status --porcelain)" ]; then
  git add -A
  git commit -m "$msg"
fi

# 先用当前 DNS 推一次
if timeout 60 git push origin master; then
  echo "推送成功（当前 DNS）"
  exit 0
fi

# 逐个尝试已知 IP
for ip in $IPS; do
  echo "尝试 github.com -> $ip"
  if timeout 8 curl -sI --resolve github.com:443:$ip https://github.com >/dev/null 2>&1; then
    echo 100200 | sudo -S sed -i -E "s/^(20\.205\.243\.166|140\.82\.112\.3|140\.82\.114\.3) github\.com/$ip github.com/" /etc/hosts 2>/dev/null || true
    grep -q "github.com" /etc/hosts || echo "$ip github.com" | sudo tee -a /etc/hosts >/dev/null
    if timeout 90 git push origin master; then
      echo "推送成功（$ip）"
      exit 0
    fi
  fi
done

echo "推送失败：所有已知 IP 均不可用" >&2
exit 1
