function yawFromQuat(qx, qy, qz, qw) {
  const siny_cosp = 2 * (qw * qz + qx * qy);
  const cosy_cosp = 1 - 2 * (qy * qy + qz * qz);
  return Math.atan2(siny_cosp, cosy_cosp);
}

function quatFromYaw(yaw) {
  return { x: 0.0, y: 0.0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
}

let ros = null;
let cmdVel = null;           // 只使用 /cmd_vel（底盘侧限制倒退）
let odomSub = null;
let amclSub = null;          // /amcl_pose 优先用于地图坐标
let mapSub = null;           // /map 占据栅格
let wsUrl = null;
let sendTimer = null;
let lastCmd = { lx: 0, az: 0 };
let ipInput, connectBtn, statusSpan, mapCanvas, mapCtx;
let latestPose = { x: 0, y: 0, yaw: 0 };
// 地图缓存
let mapInfo = null;          // {width,height,resolution,origin:{x,y}}
let mapOffscreen = null;     // 离屏 canvas
let frameCanvas = null;      // 整帧离屏合成：先绘制到该画布，再一次性拷贝到主画布
let frameCtx = null;
let mapScale = 1.0;          // 当前生效的缩放比例（= baseScale * userZoom）
let mapOffsetX = 0;          // 当前生效的偏移（= baseOffsetX + panX）
let mapOffsetY = 0;
// 视图控制：基础自适应 + 用户缩放/平移
let baseScale = 1.0;         // 地图自适应到画布的基础缩放
let baseOffsetX = 0;         // 自适应后的基础偏移（用于居中）
let baseOffsetY = 0;
let userZoom = 1.0;          // 用户缩放因子
let panX = 0, panY = 0;      // 用户平移偏移
let isPanning = false;       // 右键拖拽平移
let panLastX = 0, panLastY = 0;
const ZOOM_MIN = 0.2, ZOOM_MAX = 8.0;
// 交互式目标标注
let placingGoal = false;
let goalStart = null;        // {px, py}
let goalPreview = null;      // {px, py, yaw}
// 工作点添加预览
let addingWaypoint = false;
let wpStart = null;          // {px, py}
let wpPreview = null;        // {px, py, yaw}
let linSlider, angSlider, linVal, angVal;
let btnFwd, btnBack, btnLeft, btnRight, btnStop;
let btnNavGoal = null, btnCancelGoal = null;
let reconnectTimer = null;
let lastIp = null;
let ws = null; // 原生 WebSocket (无 roslib 时使用)

// 工作点与巡航
let waypoints = [];          // [{id,name,x,y,yaw}]
let currentTargetWpId = null; // 当前导航目标（单点或巡航）
let patrolTimer = null;
let patrolIndex = 0;
let patrolRunning = false;
let patrolPaused = false;
let patrolParams = { dist: 0.2, yaw: 0.17, timeout: 120, loop: false, dwell: 1.0, ignoreYaw: false };
let lastGoalSentAt = 0;      // 秒级时间戳
let nav2Succeeded = false;   // Nav2 BT 判定当前目标已成功
let nav2SucceededAt = 0;     // Nav2 BT 成功的时间戳
let ignoreSuccessUntil = 0;  // 发送新目标后的冷却期，忽略旧目标的成功状态

// 位姿源管理
let hasAmclPose = false;     // 收到过 /amcl_pose
let lastWorldPose = { x: 0, y: 0, yaw: 0 }; // map 坐标下的最后一次位姿

window.onload = function () {
  ipInput = null;
  connectBtn = null;
  statusSpan = document.getElementById('conn-status');
  mapCanvas = document.getElementById('map-canvas');
  if (mapCanvas) {
    mapCtx = mapCanvas.getContext('2d');
    mapCanvas.width = 480; mapCanvas.height = 360;
    mapCtx.fillStyle = '#111';
    mapCtx.fillRect(0, 0, mapCanvas.width, mapCanvas.height);
  }
  cameraImg = null;
  cameraTopicInput = null;
  applyCameraBtn = null;
  linSlider = document.getElementById('lin');
  angSlider = document.getElementById('ang');
  linVal = document.getElementById('lin-val');
  angVal = document.getElementById('ang-val');
  btnFwd = document.getElementById('forward');
  btnBack = document.getElementById('backward');
  btnLeft = document.getElementById('left');
  btnRight = document.getElementById('right');
  btnStop = document.getElementById('stop');
  btnNavGoal = document.getElementById('btn-nav-goal');
  btnCancelGoal = document.getElementById('btn-cancel-goal');

  linVal.textContent = Number(linSlider.value).toFixed(2);
  angVal.textContent = Number(angSlider.value).toFixed(2);

  linSlider.oninput = () => linVal.textContent = Number(linSlider.value).toFixed(2);
  angSlider.oninput = () => angVal.textContent = Number(angSlider.value).toFixed(2);

  if (applyCameraBtn) applyCameraBtn.onclick = applyCamera;

  bindHold(btnFwd, () => send({ lx: +Number(linSlider.value), az: 0 }));
  bindHold(btnBack, () => send({ lx: -Number(linSlider.value), az: 0 }));
  bindHold(btnLeft, () => send({ lx: 0, az: +Number(angSlider.value) }));
  bindHold(btnRight, () => send({ lx: 0, az: -Number(angSlider.value) }));
  btnStop.onclick = stop;

  if (btnNavGoal) btnNavGoal.onclick = () => { placingGoal = true; };
  if (btnCancelGoal) btnCancelGoal.onclick = cancelPlacingGoal;

  // 工作点 UI 元素
  const wpName = document.getElementById('wp-name');
  const wpX = document.getElementById('wp-x');
  const wpY = document.getElementById('wp-y');
  const wpYaw = document.getElementById('wp-yaw');
  const wpList = document.getElementById('waypoint-list');
  document.getElementById('wp-add-current').onclick = () => addWaypointFromCurrent(wpName, wpList);
  document.getElementById('wp-add-pick').onclick = () => { addingWaypoint = true; };
  document.getElementById('wp-add-manual').onclick = () => addWaypointManual(wpName, wpX, wpY, wpYaw, wpList);
  document.getElementById('wp-export').onclick = exportWaypoints;
  document.getElementById('wp-import-file').addEventListener('change', importWaypoints);
  document.getElementById('wp-clear-all').onclick = () => { if (confirm('确认清空所有工作点？')) { waypoints = []; saveWaypoints(); renderWaypointList(wpList); drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw); } };

  // 巡航控制
  document.getElementById('patrol-start').onclick = () => startPatrol(wpList);
  document.getElementById('patrol-pause').onclick = pausePatrol;
  document.getElementById('patrol-resume').onclick = resumePatrol;
  document.getElementById('patrol-stop').onclick = stopPatrol;
  // 重置视图
  const viewResetBtn = document.getElementById('view-reset');
  if (viewResetBtn) viewResetBtn.onclick = () => { userZoom = 1.0; panX = 0; panY = 0; updateViewTransform(); drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw); };
  // 读取阈值设置
  patrolParams.dist = parseFloat(document.getElementById('pat-dist').value || '0.2');
  patrolParams.yaw = parseFloat(document.getElementById('pat-yaw').value || '0.17');
  patrolParams.timeout = parseInt(document.getElementById('pat-timeout').value || '120');
  patrolParams.loop = !!document.getElementById('pat-loop').checked;
  patrolParams.dwell = parseFloat(document.getElementById('pat-dwell').value || '1.0');
  patrolParams.ignoreYaw = !!document.getElementById('pat-ignore-yaw').checked;
  ['pat-dist','pat-yaw','pat-timeout','pat-loop','pat-dwell','pat-ignore-yaw'].forEach(id => {
    const el = document.getElementById(id);
    el.addEventListener('change', () => {
      patrolParams.dist = parseFloat(document.getElementById('pat-dist').value || '0.2');
      patrolParams.yaw = parseFloat(document.getElementById('pat-yaw').value || '0.17');
      patrolParams.timeout = parseInt(document.getElementById('pat-timeout').value || '120');
      patrolParams.loop = !!document.getElementById('pat-loop').checked;
      patrolParams.dwell = parseFloat(document.getElementById('pat-dwell').value || '1.0');
      patrolParams.ignoreYaw = !!document.getElementById('pat-ignore-yaw').checked;
      saveWaypoints(); // 顺便保存参数
    });
  });

  // 从本地存储恢复工作点
  loadWaypoints();
  renderWaypointList(wpList);

  document.addEventListener('keydown', onKeyDown);
  document.addEventListener('keyup', onKeyUp);

  // 自动连接到固定 IP（用户提供）
  // 固定IP自动连接
  connect('192.168.1.16');

  // 如果页面在 https 下打开，提示混合内容可能被浏览器拦截
  if (location.protocol === 'https:') {
    console.warn('当前为 HTTPS，浏览器可能拦截 ws:// 与 http:// 的混合内容。请使用 http:// 打开本页面或配置 wss/https 反代。');
    const warn = document.createElement('div');
    warn.textContent = '提示：当前为 HTTPS，浏览器可能拦截 ws:// 与 http:// 的混合内容。建议用 http:// 打开本页面。';
    warn.style.color = 'red';
    warn.style.textAlign = 'center';
    document.body.prepend(warn);
  }

  // 交互：按 ESC 取消目标
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') {
      cancelPlacingGoal();
    }
  });

  // 地图交互：在 onload 内直接绑定（避免 DOMContentLoaded 已经触发导致未绑定）
  if (mapCanvas) {
    // 禁用右键菜单（用于右键拖拽平移）
    mapCanvas.addEventListener('contextmenu', (e) => e.preventDefault());

    // 左键：交互式目标 或 添加工作点
    mapCanvas.addEventListener('mousedown', (e) => {
      const rect = mapCanvas.getBoundingClientRect();
      if (e.button === 0) { // 左键
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        if (addingWaypoint) {
          wpStart = { px: mx, py: my };
          wpPreview = { px: mx, py: my, yaw: 0 };
        } else if (placingGoal) {
          goalStart = { px: mx, py: my };
          goalPreview = { px: mx, py: my, yaw: 0 };
        }
        drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
      } else if (e.button === 2) { // 右键：开始平移
        isPanning = true;
        panLastX = e.clientX - rect.left;
        panLastY = e.clientY - rect.top;
      }
    });

    mapCanvas.addEventListener('mousemove', (e) => {
      const rect = mapCanvas.getBoundingClientRect();
      // 左键目标/工作点朝向预览
      if ((placingGoal && goalStart) || (addingWaypoint && wpStart)) {
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        const dx = mx - goalStart.px;
        const dy = my - goalStart.py;
        const yaw = Math.atan2(-dy, dx);
        if (placingGoal && goalStart) {
          goalPreview = { px: goalStart.px, py: goalStart.py, yaw };
        }
        if (addingWaypoint && wpStart) {
          // 复用同样的角度逻辑
          wpPreview = { px: wpStart.px, py: wpStart.py, yaw };
        }
      }
      // 右键平移
      if (isPanning) {
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        const dx = mx - panLastX;
        const dy = my - panLastY;
        panX += dx;
        panY += dy;
        updateViewTransform();
        panLastX = mx; panLastY = my;
      }
      drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
    });

    mapCanvas.addEventListener('mouseup', (e) => {
      const rect = mapCanvas.getBoundingClientRect();
      if (e.button === 0) { // 左键结束
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        if (placingGoal && goalStart) {
          const startWorld = canvasToWorld(goalStart.px, goalStart.py);
          let yaw = 0;
          const dx = mx - goalStart.px;
          const dy = my - goalStart.py;
          if (Math.hypot(dx, dy) > 3) { yaw = Math.atan2(-dy, dx); } else { yaw = latestPose.yaw; }
          sendNavGoal(startWorld.x, startWorld.y, yaw);
          placingGoal = false;
          goalStart = null;
          goalPreview = null;
        } else if (addingWaypoint && wpStart) {
          const startWorld = canvasToWorld(wpStart.px, wpStart.py);
          let yaw = 0;
          const dx = mx - wpStart.px;
          const dy = my - wpStart.py;
          if (Math.hypot(dx, dy) > 3) { yaw = Math.atan2(-dy, dx); } else { yaw = latestPose.yaw; }
          // 添加后弹出命名对话框
          const nm = prompt('请输入工作点名称', autoWpName()) || '';
          addWaypoint({ name: nm, x: startWorld.x, y: startWorld.y, yaw });
          addingWaypoint = false;
          wpStart = null;
          wpPreview = null;
        }
      } else if (e.button === 2) { // 右键结束平移
        isPanning = false;
      }
      // 刷新清除预览
      drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
    });

    // 滚轮缩放（围绕光标位置缩放）
    mapCanvas.addEventListener('wheel', (e) => {
      if (!mapInfo) return;
      e.preventDefault();
      const rect = mapCanvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      // 记录缩放前光标处的世界坐标
      const worldBefore = canvasToWorld(mx, my);
      // 缩放幅度
      const zoomStep = Math.pow(1.001, -e.deltaY); // 平滑缩放
      userZoom = Math.min(ZOOM_MAX, Math.max(ZOOM_MIN, userZoom * zoomStep));
      updateViewTransform();
      // 调整平移以保持光标锚点不动
      const afterPx = worldToCanvas(worldBefore.x, worldBefore.y);
      panX += (mx - afterPx.px);
      panY += (my - afterPx.py);
      updateViewTransform();
      drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
    }, { passive: false });
  }
};

function connect(fixedIp) {
  const ip = fixedIp || (ipInput ? ipInput.value.trim() : '');
  if (!ip) { console.error('未提供机器人IP'); return; }
  wsUrl = `ws://${ip}:9090`;
  lastIp = ip;
  console.log('正在连接到', wsUrl);

  // 优先使用 roslib，如不可用则降级为原生 WebSocket 协议
  if (typeof ROSLIB !== 'undefined') {
    console.log('使用 ROSLIB 连接');
    ros = new ROSLIB.Ros({ url: wsUrl });

    ros.on('connection', () => {
      console.log('ROS 连接成功，正在设置订阅...');
      statusSpan.textContent = '已连接';
      statusSpan.style.color = 'green';
      document.body.style.backgroundColor = '#dff0d8';
      setupRosObjectsRoslib();
      // 订阅电量
      try {
        const statusTopic = new ROSLIB.Topic({ ros, name: '/scout_status', messageType: 'scout_msgs/msg/ScoutStatus' });
        statusTopic.subscribe((msg) => {
          const volt = msg.battery_voltage || 0;
          // 若消息包含百分比可读取；这里简单按 48V 标称估算百分比（可按需改进）
          const pct = Math.min(100, Math.max(0, ((volt - 42) / (54 - 42)) * 100));
          const el = document.getElementById('battery-status');
          if (el) el.textContent = `${volt.toFixed(1)} V (${pct.toFixed(0)}%)`;
        });
        console.log('已订阅 /scout_status');
        // 订阅 Nav2 BT 状态：监听 SUCCEEDED(4) 作为到达信号
        const navStatusTopic = new ROSLIB.Topic({ 
          ros, 
          name: '/navigate_to_pose/_action/status', 
          messageType: 'action_msgs/msg/GoalStatusArray'
        });
        navStatusTopic.subscribe((msg) => {
          try {
            const now = Date.now() / 1000;
            // 冷却期内忽略成功状态，避免旧目标的 SUCCEEDED 误判为新目标成功
            if (now < ignoreSuccessUntil) return;
            
            const arr = (msg && msg.status_list) || [];
            let hasSuccess = false;
            for (let i = 0; i < arr.length; i++) {
              const st = arr[i];
              // status: 4 = SUCCEEDED
              if (st && typeof st.status === 'number' && st.status === 4) {
                hasSuccess = true;
                break;
              }
            }
            if (hasSuccess && !nav2Succeeded) {
              // 首次判定成功，记录时间，开始驻留计时
              nav2Succeeded = true;
              nav2SucceededAt = now;
              const w = waypoints[patrolIndex];
              if (w) setNavStatus(`已到达：${w.name}`);
              console.log('Nav2 判定成功，开始驻留');
            } else if (!hasSuccess) {
              // 若状态不再是成功（新目标开始），复位标志
              nav2Succeeded = false;
              nav2SucceededAt = 0;
            }
          } catch (e) {
            console.warn('处理 Nav2 状态失败:', e);
          }
        });
        console.log('已订阅 /navigate_to_pose/_action/status');
      } catch (_) {}
    });

    ros.on('error', (err) => {
      console.error('WebSocket 错误: ', err);
      statusSpan.textContent = '连接错误';
      statusSpan.style.color = 'red';
      document.body.style.backgroundColor = '#f2dede';
    });

    ros.on('close', () => {
      statusSpan.textContent = '已断开';
      statusSpan.style.color = 'gray';
      document.body.style.backgroundColor = '#f7f7f7';
      teardownRosObjectsRoslib();
      scheduleReconnectRos();
    });
  } else {
    // 无 roslib：使用原生 rosbridge 协议
    console.log('ROSLIB 不可用，使用原生 WebSocket');
    try {
      ws = new WebSocket(wsUrl);
    } catch (e) {
      console.error('创建 WebSocket 失败:', e);
      return;
    }

    ws.onopen = () => {
      console.log('原生 WebSocket 连接成功');
      statusSpan.textContent = '已连接';
      statusSpan.style.color = 'green';
      document.body.style.backgroundColor = '#dff0d8';
      setupRosObjectsRaw();
    };
    ws.onerror = (err) => {
      console.error('WebSocket 错误: ', err);
      statusSpan.textContent = '连接错误';
      statusSpan.style.color = 'red';
      document.body.style.backgroundColor = '#f2dede';
    };
    ws.onclose = () => {
      statusSpan.textContent = '已断开';
      statusSpan.style.color = 'gray';
      document.body.style.backgroundColor = '#f7f7f7';
      teardownRosObjectsRaw();
      scheduleReconnectRaw();
    };
    ws.onmessage = (event) => {
      try {
        const msg = JSON.parse(event.data);
        if (msg.op === 'publish' && msg.topic === '/odometry/filtered') {
          if (!hasAmclPose) {
            const pose = msg.msg.pose.pose;
            const x = pose.position.x || 0;
            const y = pose.position.y || 0;
            const q = pose.orientation || {x:0,y:0,z:0,w:1};
            const yaw = yawFromQuat(q.x, q.y, q.z, q.w);
            document.getElementById('pos-x').textContent = x.toFixed(2);
            document.getElementById('pos-y').textContent = y.toFixed(2);
            document.getElementById('yaw').textContent = yaw.toFixed(2);
            lastWorldPose = { x, y, yaw };
            drawPoseOnMap(x, y, yaw);
          }
        }
        if (msg.op === 'publish' && msg.topic === '/amcl_pose') {
          const p = msg.msg.pose.pose;
          const x = p.position.x || 0;
          const y = p.position.y || 0;
          const q = p.orientation || {x:0,y:0,z:0,w:1};
          const yaw = yawFromQuat(q.x, q.y, q.z, q.w);
          hasAmclPose = true;
          document.getElementById('pos-x').textContent = x.toFixed(2);
          document.getElementById('pos-y').textContent = y.toFixed(2);
          document.getElementById('yaw').textContent = yaw.toFixed(2);
          lastWorldPose = { x, y, yaw };
          drawPoseOnMap(x, y, yaw);
        }
        if (msg.op === 'publish' && msg.topic === '/map') {
          handleMapRaw(msg.msg);
        }
        if (msg.op === 'publish' && msg.topic === '/navigate_to_pose/_action/status') {
          try {
            const now = Date.now() / 1000;
            // 冷却期内忽略成功状态，避免旧目标的 SUCCEEDED 误判为新目标成功
            if (now < ignoreSuccessUntil) return;
            
            const arr = (msg.msg && msg.msg.status_list) || [];
            let hasSuccess = false;
            for (let i = 0; i < arr.length; i++) {
              const st = arr[i];
              if (st && typeof st.status === 'number' && st.status === 4) {
                hasSuccess = true;
                break;
              }
            }
            if (hasSuccess && !nav2Succeeded) {
              nav2Succeeded = true;
              nav2SucceededAt = now;
              const w = waypoints[patrolIndex];
              if (w) setNavStatus(`已到达：${w.name}`);
              console.log('Nav2 判定成功（原生WS），开始驻留');
            } else if (!hasSuccess) {
              nav2Succeeded = false;
              nav2SucceededAt = 0;
            }
          } catch (e) {
            console.warn('处理 Nav2 状态失败:', e);
          }
        }
        if (msg.op === 'publish' && msg.topic === '/scout_status') {
          try {
            const volt = msg.msg.battery_voltage || 0;
            const pct = Math.min(100, Math.max(0, ((volt - 42) / (54 - 42)) * 100));
            const el = document.getElementById('battery-status');
            if (el) el.textContent = `${volt.toFixed(1)} V (${pct.toFixed(0)}%)`;
          } catch (e) {
            console.warn('处理电量状态失败:', e);
          }
        }
      } catch (e) {
        console.warn('解析消息失败:', e);
      }
    };
  }
}

function setupRosObjectsRoslib() {
  // 同时准备两个通道，保证向后兼容
  cmdVel = new ROSLIB.Topic({
    ros: ros,
    name: '/cmd_vel',
    messageType: 'geometry_msgs/Twist'
  });

  odomSub = new ROSLIB.Topic({
    ros: ros,
    name: '/odometry/filtered',
    messageType: 'nav_msgs/Odometry'
  });

  odomSub.subscribe((msg) => {
    // 若已有 AMCL 位姿（map系），忽略 odom 更新，避免帧不一致导致偏移
    if (hasAmclPose) return;
    const x = msg.pose.pose.position.x || 0;
    const y = msg.pose.pose.position.y || 0;
    const q = msg.pose.pose.orientation;
    const yaw = yawFromQuat(q.x, q.y, q.z, q.w);
    document.getElementById('pos-x').textContent = x.toFixed(2);
    document.getElementById('pos-y').textContent = y.toFixed(2);
    document.getElementById('yaw').textContent = yaw.toFixed(2);
    lastWorldPose = { x, y, yaw };
    drawPoseOnMap(x, y, yaw);
  });

  // AMCL 位姿（map 坐标）
  amclSub = new ROSLIB.Topic({
    ros: ros,
    name: '/amcl_pose',
    messageType: 'geometry_msgs/PoseWithCovarianceStamped'
  });
  amclSub.subscribe((msg) => {
    const p = msg.pose.pose;
    const x = p.position.x || 0;
    const y = p.position.y || 0;
    const q = p.orientation || {x:0,y:0,z:0,w:1};
    const yaw = yawFromQuat(q.x, q.y, q.z, q.w);
    hasAmclPose = true;
    document.getElementById('pos-x').textContent = x.toFixed(2);
    document.getElementById('pos-y').textContent = y.toFixed(2);
    document.getElementById('yaw').textContent = yaw.toFixed(2);
    lastWorldPose = { x, y, yaw };
    drawPoseOnMap(x, y, yaw);
  });

  // 地图
  mapSub = new ROSLIB.Topic({
    ros: ros,
    name: '/map',
    messageType: 'nav_msgs/OccupancyGrid'
  });
  mapSub.subscribe(handleMapRoslib);
}

function teardownRosObjectsRoslib() {
  if (odomSub) { odomSub.unsubscribe(); odomSub = null; }
  if (cmdVel) { cmdVel = null; }
  stop();
}

function scheduleReconnectRos() {
  if (!reconnectTimer && lastIp) {
    reconnectTimer = setInterval(() => {
      if (ros && ros.isConnected) return;
      console.log('尝试重连到', lastIp);
      ipInput && (ipInput.value = lastIp);
      connect();
    }, 3000);
  }
}

// ===== 无 roslib 的原生协议实现 =====
function setupRosObjectsRaw() {
  // advertise 仅 /cmd_vel
  ws.send(JSON.stringify({ op: 'advertise', topic: '/cmd_vel', type: 'geometry_msgs/Twist' }));
  // subscribe odom
  const sub = { op: 'subscribe', topic: '/odometry/filtered', type: 'nav_msgs/Odometry' };
  ws.send(JSON.stringify(sub));
  // subscribe amcl & map
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/amcl_pose', type: 'geometry_msgs/PoseWithCovarianceStamped' }));
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/map', type: 'nav_msgs/OccupancyGrid' }));
  // subscribe nav2 action status
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/navigate_to_pose/_action/status', type: 'action_msgs/msg/GoalStatusArray' }));
  // subscribe scout status
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/scout_status', type: 'scout_msgs/msg/ScoutStatus' }));
}

function teardownRosObjectsRaw() {
  try { ws && ws.close(); } catch (_) {}
  ws = null;
  stop();
}

function scheduleReconnectRaw() {
  if (!reconnectTimer && lastIp) {
    reconnectTimer = setInterval(() => {
      if (ws && ws.readyState === WebSocket.OPEN) return;
      console.log('尝试重连到', lastIp);
      ipInput && (ipInput.value = lastIp);
      connect();
    }, 3000);
  }
}

function handleMapRoslib(grid) {
  // grid: nav_msgs/OccupancyGrid
  const info = grid.info;
  const width = info.width;
  const height = info.height;
  const res = info.resolution;
  const originX = info.origin.position.x;
  const originY = info.origin.position.y;
  mapInfo = { width, height, resolution: res, origin: { x: originX, y: originY } };

  if (!mapOffscreen) mapOffscreen = document.createElement('canvas');
  mapOffscreen.width = width;
  mapOffscreen.height = height;
  const ctx = mapOffscreen.getContext('2d');
  const imgData = ctx.createImageData(width, height);

  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const srcIdx = x + (y * width);
      const v = grid.data[srcIdx];
      const dy = (height - 1 - y);
      const dstIdx = (x + dy * width) * 4;
      let r = 0, g = 0, b = 0, a = 255;
      if (v === -1) { r = g = b = 20; }
      else if (v === 0) { r = g = b = 240; }
      else { r = 0; g = 0; b = 0; }
      imgData.data[dstIdx] = r;
      imgData.data[dstIdx+1] = g;
      imgData.data[dstIdx+2] = b;
      imgData.data[dstIdx+3] = a;
    }
  }
  ctx.putImageData(imgData, 0, 0);

  const sx = mapCanvas.width / width;
  const sy = mapCanvas.height / height;
  baseScale = Math.min(sx, sy);
  baseOffsetX = (mapCanvas.width - width * baseScale) / 2;
  baseOffsetY = (mapCanvas.height - height * baseScale) / 2;
  // 初始化视图（不重置用户缩放/平移，若首次载入则奏效）
  updateViewTransform();

  drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
}

function handleMapRaw(grid) { handleMapRoslib(grid); }

function worldToCanvas(x, y) {
  if (!mapInfo) {
    const cx = mapCanvas.width / 2, cy = mapCanvas.height / 2, s = 50;
    return { px: cx + x * s, py: cy - y * s };
  }
  const wx = (x - mapInfo.origin.x) / mapInfo.resolution; // 栅格 x
  const wy = (y - mapInfo.origin.y) / mapInfo.resolution; // 栅格 y
  const px = mapOffsetX + wx * mapScale;
  const py = mapOffsetY + (mapInfo.height - wy) * mapScale;
  return { px, py };
}

function canvasToWorld(mx, my) {
  if (!mapInfo) {
    const s = 50; const cx = mapCanvas.width / 2; const cy = mapCanvas.height / 2;
    return { x: (mx - cx) / s, y: (cy - my) / s };
  }
  const wx = (mx - mapOffsetX) / mapScale;
  const wy = (my - mapOffsetY) / mapScale;
  const x = wx * mapInfo.resolution + mapInfo.origin.x;
  const y = (mapInfo.height - wy) * mapInfo.resolution + mapInfo.origin.y;
  return { x, y };
}

function drawPoseOnMap(x, y, yaw) {
  if (!mapCtx) return;
  // 确保整帧离屏画布存在且大小与可见画布一致
  if (!frameCanvas) {
    frameCanvas = document.createElement('canvas');
    frameCtx = frameCanvas.getContext('2d');
  }
  if (frameCanvas.width !== mapCanvas.width || frameCanvas.height !== mapCanvas.height) {
    frameCanvas.width = mapCanvas.width;
    frameCanvas.height = mapCanvas.height;
  }

  // 在整帧离屏画布上进行合成，保证主画布一次性拷贝，避免残影
  frameCtx.save();
  frameCtx.setTransform(1, 0, 0, 1, 0, 0);
  frameCtx.clearRect(0, 0, frameCanvas.width, frameCanvas.height);
  frameCtx.fillStyle = '#111';
  frameCtx.fillRect(0, 0, frameCanvas.width, frameCanvas.height);
  frameCtx.imageSmoothingEnabled = false;

  // 背景地图
  if (mapOffscreen) {
    frameCtx.drawImage(
      mapOffscreen,
      0, 0, mapOffscreen.width, mapOffscreen.height,
      mapOffsetX, mapOffsetY,
      mapOffscreen.width * mapScale,
      mapOffscreen.height * mapScale
    );
  }

  // 机器人
  const p = worldToCanvas(x, y);
  latestPose = { x: p.px, y: p.py, yaw };
  frameCtx.fillStyle = '#2ecc71';
  frameCtx.beginPath();
  frameCtx.arc(p.px, p.py, 5, 0, Math.PI * 2);
  frameCtx.fill();
  const len = 20;
  const ex = p.px + len * Math.cos(yaw);
  const ey = p.py - len * Math.sin(yaw);
  frameCtx.strokeStyle = '#2ecc71';
  frameCtx.beginPath();
  frameCtx.moveTo(p.px, p.py);
  frameCtx.lineTo(ex, ey);
  frameCtx.stroke();

  // 目标预览（仅在放置模式时显示）
  if (placingGoal && goalPreview) {
    frameCtx.strokeStyle = '#e67e22';
    frameCtx.fillStyle = '#e67e22';
    frameCtx.beginPath();
    frameCtx.arc(goalPreview.px, goalPreview.py, 5, 0, Math.PI * 2);
    frameCtx.fill();
    const gex = goalPreview.px + 25 * Math.cos(goalPreview.yaw);
    const gey = goalPreview.py - 25 * Math.sin(goalPreview.yaw);
    frameCtx.beginPath();
    frameCtx.moveTo(goalPreview.px, goalPreview.py);
    frameCtx.lineTo(gex, gey);
    frameCtx.stroke();
  }

  // 工作点预览（添加模式）
  if (addingWaypoint && wpPreview) {
    frameCtx.strokeStyle = '#3498db';
    frameCtx.fillStyle = '#3498db';
    frameCtx.beginPath();
    frameCtx.arc(wpPreview.px, wpPreview.py, 5, 0, Math.PI * 2);
    frameCtx.fill();
    const gex = wpPreview.px + 25 * Math.cos(wpPreview.yaw);
    const gey = wpPreview.py - 25 * Math.sin(wpPreview.yaw);
    frameCtx.beginPath();
    frameCtx.moveTo(wpPreview.px, wpPreview.py);
    frameCtx.lineTo(gex, gey);
    frameCtx.stroke();
  }

  // 已保存工作点渲染
  for (let i = 0; i < waypoints.length; i++) {
    const w = waypoints[i];
    const p = worldToCanvas(w.x, w.y);
    const r = 4;
    frameCtx.fillStyle = (w.id === currentTargetWpId) ? '#e74c3c' : '#2980b9';
    frameCtx.beginPath();
    frameCtx.arc(p.px, p.py, r, 0, Math.PI * 2);
    frameCtx.fill();
    // 朝向线
    const ex = p.px + 18 * Math.cos(w.yaw);
    const ey = p.py - 18 * Math.sin(w.yaw);
    frameCtx.strokeStyle = '#2980b9';
    frameCtx.beginPath();
    frameCtx.moveTo(p.px, p.py);
    frameCtx.lineTo(ex, ey);
    frameCtx.stroke();
    // 序号
    frameCtx.fillStyle = '#ecf0f1';
    frameCtx.font = '12px sans-serif';
    frameCtx.fillText(String(i + 1), p.px + 6, p.py - 6);
  }
  frameCtx.restore();

  // 将离屏整帧一次性拷贝到主画布，重置变换避免累积
  mapCtx.save();
  mapCtx.setTransform(1, 0, 0, 1, 0, 0);
  mapCtx.clearRect(0, 0, mapCanvas.width, mapCanvas.height);
  mapCtx.drawImage(frameCanvas, 0, 0);
  mapCtx.restore();
}

// 交互式目标：逻辑已在 window.onload 中绑定

function sendNavGoal(x, y, yaw) {
  const nowSec = Date.now() / 1000.0;
  const poseMsg = {
    header: { frame_id: 'map', stamp: { sec: Math.floor(nowSec), nanosec: Math.floor((nowSec % 1) * 1e9) } },
    pose: {
      position: { x: x, y: y, z: 0.0 },
      orientation: quatFromYaw(yaw || 0.0)
    }
  };

  // 重置 Nav2 成功标志，准备接收新目标的判定
  nav2Succeeded = false;
  nav2SucceededAt = 0;
  // 设置较短冷却期：发送新目标后 0.5 秒内忽略成功状态（避免旧目标的 SUCCEEDED 误判，但不影响快速到达）
  ignoreSuccessUntil = nowSec + 0.5;
  console.log(`发送目标 (${x.toFixed(2)}, ${y.toFixed(2)}, yaw=${yaw.toFixed(2)})`);

  if (typeof ROSLIB !== 'undefined' && ros) {
    const goalTopic = new ROSLIB.Topic({ ros, name: '/goal_pose', messageType: 'geometry_msgs/PoseStamped' });
    goalTopic.publish(new ROSLIB.Message(poseMsg));
  } else if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify({ op: 'advertise', topic: '/goal_pose', type: 'geometry_msgs/PoseStamped' }));
    ws.send(JSON.stringify({ op: 'publish', topic: '/goal_pose', msg: poseMsg }));
  } else {
    console.warn('Nav goal send failed: no ROS connection');
  }
}

function bindHold(button, onTick) {
  const start = () => {
    if (sendTimer) clearInterval(sendTimer);
    onTick();
    sendTimer = setInterval(onTick, 100);
  };
  const end = () => {
    if (sendTimer) { clearInterval(sendTimer); sendTimer = null; }
    stop();
  };
  button.addEventListener('mousedown', start);
  button.addEventListener('touchstart', start);
  ['mouseup','mouseleave','touchend','touchcancel'].forEach(evt =>
    button.addEventListener(evt, end)
  );
}

function send({ lx, az }) {
  lastCmd = { lx, az };
  if (typeof ROSLIB !== 'undefined') {
    const msg = new ROSLIB.Message({
      linear: { x: lx, y: 0.0, z: 0.0 },
      angular: { x: 0.0, y: 0.0, z: az }
    });
    if (cmdVel) cmdVel.publish(msg);
  } else {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    const payload = { linear: { x: lx, y: 0.0, z: 0.0 }, angular: { x: 0.0, y: 0.0, z: az } };
    ws.send(JSON.stringify({ op: 'publish', topic: '/cmd_vel', msg: payload }));
  }
}

function stop() {
  send({ lx: 0.0, az: 0.0 });
}

function onKeyDown(e) {
  const lin = Number(linSlider.value), ang = Number(angSlider.value);
  switch (e.key) {
    case 'ArrowUp':    send({ lx: +lin, az: 0 }); break;
    case 'ArrowDown':  send({ lx: -lin, az: 0 }); break;
    case 'ArrowLeft':  send({ lx: 0, az: +ang }); break;
    case 'ArrowRight': send({ lx: 0, az: -ang }); break;
    case ' ':          stop(); break;
  }
}

function onKeyUp(e) {
  switch (e.key) {
    case 'ArrowUp':
    case 'ArrowDown':
    case 'ArrowLeft':
    case 'ArrowRight':
      stop(); break;
  }
}

function latestPoseWorldX() { return lastWorldPose.x; }
function latestPoseWorldY() { return lastWorldPose.y; }

function cancelPlacingGoal() {
  placingGoal = false;
  goalStart = null;
  goalPreview = null;
  drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
}

// 根据 baseScale、userZoom、panX/Y 计算当前 mapScale 与偏移
function updateViewTransform() {
  mapScale = baseScale * userZoom;
  mapOffsetX = baseOffsetX + panX;
  mapOffsetY = baseOffsetY + panY;
}

// ===== 工作点：数据结构与持久化 =====
function autoWpName() {
  const idx = waypoints.length + 1;
  return `WP-${idx}`;
}

function saveWaypoints() {
  try {
    const data = {
      waypoints,
      patrolParams
    };
    localStorage.setItem('ros2_mapping_waypoints', JSON.stringify(data));
  } catch (e) { console.warn('保存工作点失败:', e); }
}

function loadWaypoints() {
  try {
    const raw = localStorage.getItem('ros2_mapping_waypoints');
    if (!raw) return;
    const data = JSON.parse(raw);
    waypoints = Array.isArray(data.waypoints) ? data.waypoints : [];
    if (data.patrolParams) patrolParams = Object.assign(patrolParams, data.patrolParams);
  } catch (e) { console.warn('读取工作点失败:', e); }
}

function addWaypoint(w) {
  const id = Date.now() + '-' + Math.floor(Math.random() * 1000);
  const name = w.name && w.name.trim() ? w.name.trim() : autoWpName();
  const entry = { id, name, x: Number(w.x), y: Number(w.y), yaw: Number(w.yaw) };
  waypoints.push(entry);
  saveWaypoints();
  const list = document.getElementById('waypoint-list');
  renderWaypointList(list);
  drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
}

function addWaypointFromCurrent(wpNameInput, listNode) {
  const name = (wpNameInput && wpNameInput.value) || '';
  addWaypoint({ name, x: lastWorldPose.x, y: lastWorldPose.y, yaw: lastWorldPose.yaw });
}

function addWaypointManual(wpNameInput, wpXInput, wpYInput, wpYawInput, listNode) {
  const name = (wpNameInput && wpNameInput.value) || '';
  const x = parseFloat(wpXInput.value);
  const y = parseFloat(wpYInput.value);
  const yaw = parseFloat(wpYawInput.value);
  if (Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(yaw)) {
    addWaypoint({ name, x, y, yaw });
  } else {
    alert('请输入有效的 X/Y/Yaw');
  }
}

function renderWaypointList(listNode) {
  if (!listNode) listNode = document.getElementById('waypoint-list');
  listNode.innerHTML = '';
  waypoints.forEach((w, idx) => {
    const li = document.createElement('li');
    li.style.marginBottom = '6px';
    li.style.listStyle = 'none';
    li.style.borderBottom = '1px dashed #ddd';
    li.style.paddingBottom = '6px';

    const title = document.createElement('div');
    title.textContent = `${idx + 1}. ${w.name}  (x=${w.x.toFixed(2)}, y=${w.y.toFixed(2)}, yaw=${w.yaw.toFixed(2)})`;
    li.appendChild(title);

    const btnRow = document.createElement('div');
    const navBtn = document.createElement('button'); navBtn.textContent = '导航到';
    const upBtn = document.createElement('button'); upBtn.textContent = '上移';
    const downBtn = document.createElement('button'); downBtn.textContent = '下移';
    const delBtn = document.createElement('button'); delBtn.textContent = '删除';
    btnRow.appendChild(navBtn); btnRow.appendChild(upBtn); btnRow.appendChild(downBtn); btnRow.appendChild(delBtn);
    btnRow.style.display = 'flex'; btnRow.style.gap = '6px'; btnRow.style.marginTop = '4px';
    li.appendChild(btnRow);

    navBtn.onclick = () => navigateToWaypoint(w.id);
    upBtn.onclick = () => { if (idx > 0) { const t = waypoints[idx-1]; waypoints[idx-1] = waypoints[idx]; waypoints[idx] = t; saveWaypoints(); renderWaypointList(listNode); drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);} };
    downBtn.onclick = () => { if (idx < waypoints.length-1) { const t = waypoints[idx+1]; waypoints[idx+1] = waypoints[idx]; waypoints[idx] = t; saveWaypoints(); renderWaypointList(listNode); drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);} };
    delBtn.onclick = () => { waypoints = waypoints.filter(x => x.id !== w.id); saveWaypoints(); renderWaypointList(listNode); drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw); };

    listNode.appendChild(li);
  });
}

// 导出/导入
function exportWaypoints() {
  const data = { waypoints, patrolParams };
  const blob = new Blob([JSON.stringify(data, null, 2)], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url; a.download = 'waypoints.json'; a.click();
  URL.revokeObjectURL(url);
}

function importWaypoints(evt) {
  const file = evt.target.files && evt.target.files[0];
  if (!file) return;
  const reader = new FileReader();
  reader.onload = () => {
    try {
      const data = JSON.parse(reader.result);
      waypoints = Array.isArray(data.waypoints) ? data.waypoints : [];
      if (data.patrolParams) patrolParams = Object.assign(patrolParams, data.patrolParams);
      saveWaypoints();
      renderWaypointList();
      drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
    } catch (e) { alert('JSON 解析失败'); }
  };
  reader.readAsText(file);
}

// 单点导航
function navigateToWaypoint(id) {
  const w = waypoints.find(x => x.id === id);
  if (!w) return;
  currentTargetWpId = id;
  sendNavGoal(w.x, w.y, w.yaw);
  setNavStatus(`导航中 → ${w.name}`);
  drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
}

// 巡航
function startPatrol(listNode) {
  if (!waypoints.length) { alert('没有工作点'); return; }
  if (patrolRunning) { alert('巡航已在进行'); return; }
  patrolIndex = 0;
  patrolRunning = true;
  patrolPaused = false;
  nav2Succeeded = false;
  nav2SucceededAt = 0;
  console.log('开始巡航，共 ' + waypoints.length + ' 个工作点');
  
  const w = waypoints[patrolIndex];
  currentTargetWpId = w.id;
  
  // 检查是否已经在第一个点：如果已到达，直接标记成功并开始驻留，不发送目标
  if (isArrived(w)) {
    console.log('当前已在第一个点，直接标记成功并开始驻留');
    nav2Succeeded = true;
    nav2SucceededAt = Date.now() / 1000;
    setNavStatus(`已到达：${w.name}`);
  } else {
    // 未到达，发送目标
    sendNavGoal(w.x, w.y, w.yaw);
    setNavStatus(`导航中 → ${w.name}`);
    lastGoalSentAt = Date.now() / 1000;
  }
  
  if (patrolTimer) clearTimeout(patrolTimer);
  patrolTimer = setTimeout(tickPatrol, 500);
}

function pausePatrol() { patrolPaused = true; }
function resumePatrol() { if (patrolRunning) { patrolPaused = false; tickPatrol(); } }
function stopPatrol() { patrolRunning = false; patrolPaused = false; currentTargetWpId = null; if (patrolTimer) { clearTimeout(patrolTimer); patrolTimer = null; } drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw); }

function tickPatrol() {
  if (!patrolRunning) return;
  if (patrolPaused) { patrolTimer = setTimeout(tickPatrol, 500); return; }
  if (!waypoints.length) { stopPatrol(); return; }
  
  const now = Date.now() / 1000;
  const w = waypoints[patrolIndex];
  
  // 核心逻辑：仅依赖 Nav2 BT 的成功判定，不用位置阈值
  if (nav2Succeeded) {
    // Nav2 已判定成功，等待驻留时间后推进到下一个点
    const dwellTime = patrolParams.dwell || 1.0;
    if (now - nav2SucceededAt >= dwellTime) {
      // 驻留时间到，推进到下一个点
      patrolIndex += 1;
      if (patrolIndex >= waypoints.length) {
        if (patrolParams.loop) {
          patrolIndex = 0;
        } else {
          setNavStatus(`巡航完成`);
          stopPatrol();
          return;
        }
      }
      const next = waypoints[patrolIndex];
      currentTargetWpId = next.id;
      nav2Succeeded = false;
      nav2SucceededAt = 0;
      console.log(`驻留完成，推进到 [${patrolIndex+1}/${waypoints.length}]: ${next.name}`);
      // 检查是否已经在下一个点：如果是，直接标记成功，不发送目标
      if (isArrived(next)) {
        console.log('已在下一个点，直接标记成功');
        nav2Succeeded = true;
        nav2SucceededAt = now;
        setNavStatus(`已到达：${next.name}`);
      } else {
        sendNavGoal(next.x, next.y, next.yaw);
        setNavStatus(`导航中 → ${next.name}`);
        lastGoalSentAt = now;
      }
    } else {
      // 驻留中，不重复发送目标
      setNavStatus(`已到达：${w.name} (驻留${(dwellTime - (now - nav2SucceededAt)).toFixed(1)}s)`);
    }
  } else {
    // 未收到 Nav2 成功：检查位置兜底（5秒后启用，避免被冷却期阻塞）
    if ((now - lastGoalSentAt > 5.0) && isArrived(w)) {
      console.log('Nav2 未报告成功，但位置已到达，使用位置阈值兜底');
      nav2Succeeded = true;
      nav2SucceededAt = now;
      setNavStatus(`已到达：${w.name}`);
    }
    // 未到达：超时保护
    else if (patrolParams.timeout && (now - lastGoalSentAt > patrolParams.timeout)) {
      console.log(`目标超时(${(now - lastGoalSentAt).toFixed(1)}s)，跳过当前点`);
      patrolIndex += 1;
      if (patrolIndex >= waypoints.length) {
        if (patrolParams.loop) { patrolIndex = 0; }
        else { stopPatrol(); return; }
      }
      const next = waypoints[patrolIndex];
      currentTargetWpId = next.id;
      nav2Succeeded = false;
      nav2SucceededAt = 0;
      console.log(`超时跳转到 [${patrolIndex+1}/${waypoints.length}]: ${next.name}`);
      // 检查是否已经在下一个点
      if (isArrived(next)) {
        console.log('已在跳转后的点，直接标记成功');
        nav2Succeeded = true;
        nav2SucceededAt = now;
        setNavStatus(`已到达：${next.name}`);
      } else {
        sendNavGoal(next.x, next.y, next.yaw);
        setNavStatus(`导航中 → ${next.name}`);
        lastGoalSentAt = now;
      }
    }
    else {
      // 正在导航中，不重复发送目标
      setNavStatus(`导航中 → ${w.name}`);
    }
  }
  
  drawPoseOnMap(latestPoseWorldX(), latestPoseWorldY(), latestPose.yaw);
  if (patrolTimer) clearTimeout(patrolTimer);
  patrolTimer = setTimeout(tickPatrol, 300);
}


function isArrived(w) {
  const dx = lastWorldPose.x - w.x;
  const dy = lastWorldPose.y - w.y;
  const dist = Math.hypot(dx, dy);
  const yawErr = Math.atan2(Math.sin(lastWorldPose.yaw - w.yaw), Math.cos(lastWorldPose.yaw - w.yaw));
  const okYaw = patrolParams.ignoreYaw ? true : Math.abs(yawErr) <= patrolParams.yaw;
  const arrived = dist <= patrolParams.dist && okYaw;
  return arrived;
}


// 导航状态显示
function setNavStatus(text) {
  const el = document.getElementById('nav-status');
  if (!el) return;
  el.textContent = text;
}



