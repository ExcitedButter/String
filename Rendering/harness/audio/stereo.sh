# Keep the video stream intact while changing only the information in the sound.
stereo_controls() {
    local source="$1" out="$2" base
    base="$(basename "$source" .mp4)"
    mkdir -p "$out"
    # Keep two output channels for playback. Mid/side coding with no
    # synthesized noise keeps the difference channel silent after decoding.
    ffmpeg -nostdin -y -loglevel error -i "$source" \
        -c:v copy -af volume=0 -c:a aac -b:a 192k "$out/${base}_mute.mp4" \
        -c:v copy -af 'pan=stereo|c0=0.5*c0+0.5*c1|c1=0.5*c0+0.5*c1' -c:a aac -b:a 192k \
        -aac_ms 1 -aac_pns 0 -aac_is 0 "$out/${base}_mono.mp4" \
        -c:v copy -af 'pan=stereo|c0=c1|c1=c0' -c:a aac -b:a 192k "$out/${base}_swap.mp4"
}
