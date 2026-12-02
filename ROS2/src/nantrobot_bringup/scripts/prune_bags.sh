#!/usr/bin/env bash
# Delete the oldest bags until the bag folder is under a size cap.
#   BAG_DIR     folder holding the bags (default: ~/bags, where control.launch.xml records)
#   BAG_MAX_MB  size cap in MB (default: 5000)
set -u
dir="${BAG_DIR:-$HOME/bags}"
max_kb=$(( ${BAG_MAX_MB:-5000} * 1024 ))

if [ -z "$dir" ] || [ "$dir" = "/" ] || [ ! -d "$dir" ]; then
  exit 0
fi

while [ "$(du -sk "$dir" | cut -f1)" -gt "$max_kb" ]; do
  oldest=$(ls -1dt "$dir"/*/ 2>/dev/null | tail -n 1)
  [ -n "$oldest" ] || break
  if [ -e "${oldest}metadata.yaml" ] || compgen -G "${oldest}*.mcap" > /dev/null; then
    rm -rf -- "$oldest"
    echo "Pruned bag $oldest"
  else
    echo "Not a bag, stopping: $oldest"
    break
  fi
done
