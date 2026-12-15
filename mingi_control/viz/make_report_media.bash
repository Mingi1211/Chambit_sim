#!/usr/bin/env bash
# 최종 보고(real_logs/1124_final/report/)의 표·그림·GIF·영상을 데이터에서 다시 만드는 명령 모음. 김민기 (11/23 ~ 11/25 실제 쓴 명령 그대로)
# 사용: bash make_report_media.bash [표|그림|gif|영상|전부]   (기본 전부)
# 필요: real_logs/1124_final/ 원본 런 데이터 (저장소에 없음, Drive 데이터 zip), ffmpeg, NanumGothic/NanumSquare 폰트, matplotlib, opencv, Pillow
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
D=$ROOT/real_logs/1124_final; O=$D/report; mkdir -p "$O"
export TMPDIR=${TMPDIR:-/tmp/report_media}; mkdir -p "$TMPDIR"
F=/usr/share/fonts/truetype/nanum/NanumGothic.ttf
what=${1:-전부}
ENC="-c:v libx264 -profile:v main -level 4.0 -pix_fmt yuv420p -crf 22 -movflags +faststart"   # 어디서나 재생되게 (High 프로파일은 일부 미리보기에서 검게 나옴)

# ── 표: 검증표·개발 과정 표·강성 계산 ─────────────────────────────────────────
if [[ $what == 표 || $what == 전부 ]]; then
  cd "$ROOT/mingi_control/stiffness"
  python3 final_check.py --out "$O/final_check.md"          # 최종 강성 검증 (내력 ≤ 36.4 N, 리더 오차, 놓을 때 낙하, 파지 멈춤 각)
  python3 final_table.py > "$O/final_table.md"              # 개발 과정 전체 (A/H/C/D/E/G)
  python3 k_window.py --urdf "$ROOT/docs/1124_final/robot_description.urdf" --delta 0.0650 0.0017 --F_s 6.0 4.7 --base_final 0.019 > "$O/k_window.txt"
  python3 follower_stretch.py --dir "$D" --tags V1 V5 V6 V7 --bins   # 팔로워 손 뻗음 (화면 출력만)
fi

# ── 그림: 베이스 수정 전·후, 손 내력 비교, 떨림 스펙트럼 ─────────────────────
if [[ $what == 그림 || $what == 전부 ]]; then
  cd "$ROOT/mingi_control/stiffness"
  python3 plot_curve.py base --dir "$D" --tags A1_K40_off A2_K40_off A3_K40_off H1_K40_both H2_K40_both H3_K40_both \
      C1_K110_both C2_K110_both C3_K110_both D1_K500_both D2_K500_both D3_K500_both --side_offset 0.0575 --out "$O/base_after_fix_12runs.png"
  python3 plot_curve.py base --dir "$ROOT/real_logs/1123_curve_trials" --tags b1_K40_off b2_K40_off b3_K40_off b4_K40_off b5_K40_off \
      --side_offset 0.20 --out "$O/base_before_fix_1123.png"
  python3 plot_curve.py force --dir "$D" --tags A1_K40_off A2_K40_off A3_K40_off H1_K40_both H2_K40_both H3_K40_both \
      --labels "보상 없음 A1" "보상 없음 A2" "보상 없음 A3" "보상 있음 H1" "보상 있음 H2" "보상 있음 H3" --out "$O/force_compare_AH.png"
  python3 hand_spectrum.py --dir "$D" --tags A1_K40_off A2_K40_off A3_K40_off H1_K40_both H2_K40_both H3_K40_both --out "$O/hand_spectrum_AH.png"
fi

# ── GIF: RViz 손 힘·내력 + 내력 그래프 두 조건 나란히 (compare_gif.py) ────────
if [[ $what == gif || $what == 전부 ]]; then
  cd "$ROOT/mingi_control/viz"
  C="--crop 860:700:470:220"                                  # RViz 녹화에서 로봇·박스 부분만
  # 최종 강성 (발표용)
  python3 compare_gif.py --dir "$D" --tags M1 L1 --labels "최종 강성, 마찰 보상 없음" "최종 강성, 마찰 보상 있음" $C --out "$O/gif_final_friction.gif"
  python3 compare_gif.py --dir "$D" --tags L1 P1 --labels "팔로워 K_F 40 (상한 406 안)" "팔로워 K_F 500 (상한 초과)" $C --out "$O/gif_final_follower_stiffness.gif"
  # 개발 과정 (리더 500/500/400 시절)
  python3 compare_gif.py --dir "$D" --tags A1_K40_off H2_K40_both --labels "마찰 보상 없음 (K_F 40)" "마찰 보상 있음 (K_F 40)" $C --out "$O/gif1_friction_comp.gif"
  python3 compare_gif.py --dir "$D" --tags C1_K110_both D1_K500_both --labels "재산정 K_F (110, 510) + 보상" "과대 K_F 500 + 보상" $C --out "$O/gif2_stiffness_s0575.gif"
  python3 compare_gif.py --dir "$D" --tags E3_s020_K30_both E5_s020_K500_both --labels "0.2 m: K_F (30, 510) + 보상" "0.2 m: K_F 500 + 보상" $C --out "$O/gif3_stress_s020.gif"
fi

# ── 영상: Gazebo 녹화 → 시뮬 시간 기준 배속 + 단계 자막 ─────────────────────
if [[ $what == 영상 || $what == 전부 ]]; then
  # (1) 주행 구간만 녹화한 런(_raw.mp4, 벽시계) → 20 s로 맞추고 제목 자막 → GIF
  gz_clip() {   # <tag> <출력 이름> <제목> <부제>
    local dur sp; dur=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$D/$1_raw.mp4"); sp=$(python3 -c "print($dur/20)")
    ffmpeg -loglevel error -y -i "$D/$1_raw.mp4" -vf "setpts=PTS/$sp,fps=15,drawtext=fontfile=$F:text='$3':x=10:y=8:fontsize=16:fontcolor=black:box=1:boxcolor=white@0.8,drawtext=fontfile=$F:text='$4':x=10:y=32:fontsize=14:fontcolor=black:box=1:boxcolor=white@0.8" $ENC -an "$O/$2.mp4"
    ffmpeg -loglevel error -y -i "$O/$2.mp4" -vf "fps=8,scale=480:-2:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=96[p];[s1][p]paletteuse=dither=bayer" "$O/$2.gif"
  }
  gz_clip L6 gazebo_final_s0575 "최종 설계 곡선 주행 운반 (리더 531/180/837, 팔로워 40/40/837)" "위에서 봄 · 옆 이탈 0.0575 m · 박스 2 kg · 초록=받침대(y 2 m)"
  gz_clip G1_gz_s0575_K110_both gazebo_curve_s0575 "곡선 주행 (옆 이탈 0.0575 m = 1주차 실측)" "위에서 봄 · 박스 2 kg · 초록=받침대(y 2 m)"
  gz_clip G2_gz_s020_K30_both gazebo_curve_s020 "곡선 주행 (옆 이탈 0.2 m, 스트레스)" "위에서 봄 · 박스 2 kg · 초록=받침대(y 2 m)"

  # (2) 풀 녹화 런(_full_raw.mp4 + _clock.csv, run1.bash FULLREC=1) → full_video.py
  #     배속은 시뮬 시간 기준: 들기·주행·내려놓기·그리퍼 열기 ×0.5, 접근·파지·대기 ×2. 오른쪽 위에 단계 이름·배속
  cd "$ROOT/mingi_control/viz"
  for x in "V1|final_full_curve|final_curve_drive" "V2|final_full_straight_side|" "V5|final_full_curve_follower|final_curve_drive_follower" \
           "V6|final_full_curve_top_follow|final_curve_drive_top_follow" "V7||final_curve_drive_r2close"; do
    IFS='|' read t full drive <<< "$x"
    [[ -n $full ]] && python3 full_video.py "$D" "$t" "$O/$full.mp4"
    [[ -n $drive ]] && python3 full_video.py "$D" "$t" "$O/$drive.mp4" --only "베이스 주행"
  done
  # (3) V6 주행 구간을 박스(주황) 색으로 따라가며 오른쪽(팔로워 r2) 2배 확대
  python3 zoom_box.py "$O/final_curve_drive_top_follow.mp4" "$O/final_curve_drive_top_follow_zoom.mp4" "V6 확대 · 오른쪽 = 팔로워(r2) · 곡선 주행 ×0.5"
  # (4) 호환 인코딩 (Main 프로파일)
  for f in "$O"/final_*.mp4; do ffmpeg -loglevel error -y -i "$f" $ENC -an "${f%.mp4}.tmp.mp4" && mv "${f%.mp4}.tmp.mp4" "$f"; done
fi
echo "완료: $O"
