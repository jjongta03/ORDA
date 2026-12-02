param(
    [switch]$Once,
    [ValidateRange(0, 232)]
    [int]$DomainId = 42
)

$topic = '/autonomy/perception/detections'
$echoCommand = "ros2 topic echo --no-daemon --full-length $topic std_msgs/msg/String"
if ($Once) {
    $echoCommand = "timeout --foreground 15s $echoCommand --once"
}

$command = @"
source /opt/ros/jazzy/setup.bash || exit 1
export ROS_DOMAIN_ID=$DomainId RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONUNBUFFERED=1
echo '--- ROS publishers and subscribers ---'
ros2 topic info --no-daemon --verbose $topic
echo '--- Detection JSON (Ctrl+C to stop) ---'
exec $echoCommand
"@

& wsl.exe -d Ubuntu-24.04 -- bash -lc ($command -replace "\r", '')
$exitCode = $LASTEXITCODE
if ($exitCode -eq 124) {
    Write-Warning 'No detection message received within 15 seconds. Check whether the object_detection publisher is running.'
}
exit $exitCode