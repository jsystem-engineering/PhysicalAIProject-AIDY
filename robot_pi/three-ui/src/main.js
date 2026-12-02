import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";

const HOME = {
    "1": 180,
    "2": 65,
    "3": 120,
    "4": 80,
    "5": 180,
    "6": 35
};
const JOINTS = {
    "1": {
        label: "베이스 회전",
        zero: 180,
        min: 10,
        max: 180,
        lower: -1.5,
        upper: 1.5
    },

    "2": {
        label: "어깨 관절",
        zero: 90,
        min: 10,
        max: 170,
        lower: -1.5,
        upper: 1.5,
    },

    "3": {
        label: "팔꿈치 관절",
        zero: 90,
        min: 10,
        max: 170,
        lower: -1.5,
        upper: 1.5
    },

    "4": {
        label: "손목 굽힘",
        zero: 90,
        min: 10,
        max: 170,
        lower: -1.5,
        upper: 1.5
    },

    "5": {
        label: "손목 회전",
        zero: 180,
        min: 10,
        max: 180,
        lower: -1.5,
        upper: 1.5
    },

    "6": {
        label: "집게",
        min: 10,
        max: 170,
        lower: 0,
        upper: 0.263
    }
};

const values = { ...HOME };

const viewer = document.getElementById("viewer");
const jointContainer = document.getElementById("joints");
const status = document.getElementById("status");
const homeButton = document.getElementById("home");
const sendButton = document.getElementById("send");


const scene = new THREE.Scene();
scene.background = new THREE.Color(0xe8eef6);

const camera = new THREE.PerspectiveCamera(
    45,
    1,
    0.01,
    10
);

camera.up.set(0, 0, 1);
camera.position.set(0.65, -0.8, 0.55);

const renderer = new THREE.WebGLRenderer({
    antialias: true
});

renderer.setPixelRatio(
    Math.min(window.devicePixelRatio, 2)
);

renderer.shadowMap.enabled = true;
renderer.outputColorSpace = THREE.SRGBColorSpace;

viewer.appendChild(renderer.domElement);

const controls = new OrbitControls(
    camera,
    renderer.domElement
);

controls.target.set(0, 0, 0.25);
controls.enableDamping = true;
controls.update();


scene.add(
    new THREE.HemisphereLight(
        0xffffff,
        0x526070,
        2.5
    )
);

const light = new THREE.DirectionalLight(
    0xffffff,
    3
);

light.position.set(1, -1, 1.5);
light.castShadow = true;

scene.add(light);

const floor = new THREE.Mesh(
    new THREE.CircleGeometry(0.75, 64),
    new THREE.MeshStandardMaterial({
        color: 0xd8e0ea,
        roughness: 0.9
    })
);

floor.receiveShadow = true;
scene.add(floor);

const grid = new THREE.GridHelper(
    1.4,
    14
);

grid.rotation.x = Math.PI / 2;
grid.position.z = 0.001;

scene.add(grid);

const orange = new THREE.MeshStandardMaterial({
    color: 0xff8500
});

const dark = new THREE.MeshStandardMaterial({
    color: 0x30343b
});

const silver = new THREE.MeshStandardMaterial({
    color: 0xd4d8de,
    metalness: 0.4,
    roughness: 0.45
});

function cylinder(radius, length, material) {
    const geometry = new THREE.CylinderGeometry(
        radius,
        radius,
        length,
        32
    );

    const mesh = new THREE.Mesh(
        geometry,
        material
    );

    mesh.rotation.x = Math.PI / 2;
    mesh.position.z = length / 2;
    mesh.castShadow = true;
    mesh.receiveShadow = true;

    return mesh;
}

const robot = new THREE.Group();
scene.add(robot);

const base = cylinder(
    0.075,
    0.09,
    dark
);

robot.add(base);

const joint1 = new THREE.Group();
joint1.position.set(0, 0, 0.09);

robot.add(joint1);

joint1.add(
    cylinder(
        0.02,
        0.04,
        orange
    )
);

const joint2 = new THREE.Group();
joint2.position.set(0, 0, 0.04);

joint1.add(joint2);

joint2.add(
    cylinder(
        0.02,
        0.105,
        orange
    )
);

const joint3 = new THREE.Group();
joint3.position.set(0, 0, 0.105);

joint2.add(joint3);

joint3.add(
    cylinder(
        0.02,
        0.15,
        orange
    )
);

const joint4 = new THREE.Group();
joint4.position.set(0, 0, 0.15);

joint3.add(joint4);

joint4.add(
    cylinder(
        0.025,
        0.045,
        orange
    )
);

const joint5 = new THREE.Group();
joint5.position.set(0, 0, 0.045);

joint4.add(joint5);

joint5.add(
    cylinder(
        0.025,
        0.03,
        dark
    )
);

const leftFingerJoint = new THREE.Group();

leftFingerJoint.position.set(
    0,
    0.0225,
    0.03
);

joint5.add(leftFingerJoint);

leftFingerJoint.add(
    cylinder(
        0.005,
        0.07,
        silver
    )
);

const rightFingerJoint = new THREE.Group();

rightFingerJoint.position.set(
    0,
    -0.0225,
    0.03
);

joint5.add(rightFingerJoint);

rightFingerJoint.add(
    cylinder(
        0.005,
        0.07,
        silver
    )
);

function servoToModelRadians(number) {
    const config = JOINTS[number];

    if (config.zero === undefined) {
        return 0;
    }

    const servoAngle = THREE.MathUtils.clamp(
        values[number],
        config.min,
        config.max
    );

    const modelAngle = THREE.MathUtils.degToRad(
        servoAngle - config.zero
    );

    return THREE.MathUtils.clamp(
        modelAngle,
        config.lower,
        config.upper
    );
}

function gripperRadians() {
    const config = JOINTS["6"];

    const servoAngle = THREE.MathUtils.clamp(
        values["6"],
        config.min,
        config.max
    );

    const ratio =
        (servoAngle - config.min) /
        (config.max - config.min);

    return THREE.MathUtils.lerp(
        config.lower,
        config.upper,
        ratio
    );
}

function updateRobot() {
    joint1.rotation.z = servoToModelRadians("1");

    
    joint2.rotation.y = servoToModelRadians("2");
    joint3.rotation.y = servoToModelRadians("3");
    joint4.rotation.y = servoToModelRadians("4");

   
    joint5.rotation.z = servoToModelRadians("5");

   
    const angle = gripperRadians();

    leftFingerJoint.rotation.x = angle;
    rightFingerJoint.rotation.x = -angle;
}

/* 슬라이더 생성 */

for (const [number, config] of Object.entries(JOINTS)) {
    const wrapper = document.createElement("div");

    wrapper.className = "joint";

    wrapper.innerHTML = `
        <div class="joint-title">
            <span>
                ${number}. ${config.label}
            </span>

            <span
                class="value"
                id="value-${number}"
            >
                ${values[number]}°
            </span>
        </div>

        <input
            id="slider-${number}"
            type="range"
            min="${config.min}"
            max="${config.max}"
            step="1"
            value="${values[number]}"
        >

        <div class="joint-range">
            <span>${config.min}°</span>
            <span>${config.max}°</span>
        </div>
    `;

    jointContainer.appendChild(wrapper);

    const slider = document.getElementById(
        `slider-${number}`
    );

    const label = document.getElementById(
        `value-${number}`
    );

    slider.addEventListener("input", () => {
        const requestedValue = Number(
            slider.value
        );

        values[number] = THREE.MathUtils.clamp(
            requestedValue,
            config.min,
            config.max
        );

        label.textContent =
            `${values[number]}°`;

        updateRobot();
    });
}

/* 기본 자세 버튼 */

homeButton.addEventListener("click", () => {
    for (const [number, angle] of Object.entries(HOME)) {
        const config = JOINTS[number];

        const safeAngle = THREE.MathUtils.clamp(
            angle,
            config.min,
            config.max
        );

        values[number] = safeAngle;

        document.getElementById(
            `slider-${number}`
        ).value = safeAngle;

        document.getElementById(
            `value-${number}`
        ).textContent = `${safeAngle}°`;
    }

    updateRobot();

    status.textContent =
        "3D 모델을 기본 자세로 변경했습니다.";
});

/* 안전한 전송값 생성 */

function getSafeJointValues() {
    const safeValues = {};

    for (const [number, config] of Object.entries(JOINTS)) {
        safeValues[number] = THREE.MathUtils.clamp(
            Number(values[number]),
            config.min,
            config.max
        );
    }

    return safeValues;
}

/* Node-RED 전송 버튼 */

sendButton.addEventListener("click", async () => {
    sendButton.disabled = true;
    status.textContent = "Node-RED로 전송 중...";

    const safeValues = getSafeJointValues();

    try {
        const response = await fetch("/api/joints", {
            method: "POST",

            headers: {
                "Content-Type": "application/json"
            },

            body: JSON.stringify({
                joints: safeValues
            })
        });

        const text = await response.text();

        if (!response.ok) {
            throw new Error(
                `HTTP ${response.status}: ${text}`
            );
        }

        status.textContent =
            "전송 성공: " +
            JSON.stringify(safeValues);

    } catch (error) {
        console.error(error);

        status.textContent =
            `전송 실패: ${error.message}`;

    } finally {
        sendButton.disabled = false;
    }
});

/* 화면 크기 조정 */

function resize() {
    const width = viewer.clientWidth;
    const height = viewer.clientHeight;

    if (width <= 0 || height <= 0) {
        return;
    }

    camera.aspect = width / height;
    camera.updateProjectionMatrix();

    renderer.setSize(
        width,
        height,
        false
    );
}

window.addEventListener(
    "resize",
    resize
);

/* 애니메이션 */

function animate() {
    requestAnimationFrame(animate);

    controls.update();

    renderer.render(
        scene,
        camera
    );
}

/* 초기 실행 */

updateRobot();
resize();
animate();
