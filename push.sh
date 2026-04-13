#!/bin/bash
PATH=/usr/local/sbin:/usr/local/bin:/sbin:/bin:/usr/sbin:/usr/bin:/mingw64/bin:/c/Windows/System32:/opt/homebrew/bin

export LANG=en_US.UTF-8

BLUE='\033[1;34m'
GREEN='\033[1;32m'
NC='\033[0m' # No Color

command="$1"
command2="$2"

homePath=`cd $(dirname $0); pwd -P`

function backup(){


  # 获取脚本路径
  homePath=`cd $(dirname $0); pwd -P`
  cd $homePath

  git config user.name "default" 
  git config user.email "default@default.com"
  git config core.longpaths true

  echo -e "${BLUE}-- git pull --${NC}"
  git pull

  echo -e "${BLUE}-- git commit --${NC}"
  git add --all
  echo '"'backup at $(date) '"' | xargs git commit -m

  echo -e "${BLUE}-- git push --${NC}"
  git push

  echo -e "${GREEN}-- backed up --${NC}"
  git status

  changed=`git fetch origin && git branch -vv | grep '\[origin/master\] backup'`

  if [ -n "$changed" ]; then
    echo "UPDATED"
  else
    echo "ERROR"
  fi

}

backup


# 编辑 .zshrc 文件，添加 alias bk='bash /Users/edy/codes/space/work_mac/push.sh'
