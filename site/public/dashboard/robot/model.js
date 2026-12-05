// Load the bundled cell URDF's visual geometry and joint hierarchy.
import * as THREE from "./vendor/three.module.js";
import { STLLoader } from "./vendor/STLLoader.js";
import { urdfAngles } from "./state.js";

function vector(text, fallback = "0 0 0") {
  return (text || fallback).trim().split(/\s+/).map(Number);
}

function origin(object, element) {
  object.position.fromArray(vector(element?.getAttribute("xyz")));
  const [roll, pitch, yaw] = vector(element?.getAttribute("rpy"));
  object.rotation.set(roll, pitch, yaw, "ZYX");
}

export async function loadModel(url) {
  const response = await fetch(url);
  if (!response.ok) throw new Error("Cell model unavailable");
  const xml = new DOMParser().parseFromString(await response.text(), "application/xml");
  if (xml.querySelector("parsererror")) throw new Error("Invalid cell model");
  const root = xml.documentElement;
  const links = new Map();
  const joints = new Map();
  const materials = new Map();
  const loader = new STLLoader();
  const pending = [];
  for (const material of root.querySelectorAll(":scope > material")) {
    const rgba = vector(material.querySelector("color")?.getAttribute("rgba"), "0.7 0.7 0.7 1");
    materials.set(material.getAttribute("name"), new THREE.MeshStandardMaterial({
      color: new THREE.Color(...rgba.slice(0, 3)), roughness: 0.62, metalness: 0.18,
    }));
  }
  for (const link of root.querySelectorAll(":scope > link")) {
    const group = new THREE.Group();
    group.name = link.getAttribute("name");
    links.set(group.name, group);
    for (const visual of link.querySelectorAll(":scope > visual")) {
      const placement = new THREE.Group();
      origin(placement, visual.querySelector("origin"));
      group.add(placement);
      const material = materials.get(visual.querySelector("material")?.getAttribute("name"));
      const geometry = visual.querySelector("geometry");
      const mesh = geometry.querySelector("mesh");
      const box = geometry.querySelector("box");
      const cylinder = geometry.querySelector("cylinder");
      function add(shape) {
        const object = new THREE.Mesh(shape, material);
        if (mesh) object.scale.fromArray(vector(mesh.getAttribute("scale"), "1 1 1"));
        placement.add(object);
      }
      if (mesh) {
        pending.push(loader.loadAsync(new URL(mesh.getAttribute("filename"), url).href).then(add));
      } else if (box) {
        add(new THREE.BoxGeometry(...vector(box.getAttribute("size"))));
      } else if (cylinder) {
        const radius = Number(cylinder.getAttribute("radius"));
        const shape = new THREE.CylinderGeometry(radius, radius, Number(cylinder.getAttribute("length")), 24);
        shape.rotateX(Math.PI / 2);
        add(shape);
      } else {
        throw new Error("Unsupported visual geometry");
      }
    }
  }
  for (const joint of root.querySelectorAll(":scope > joint")) {
    const placement = new THREE.Group();
    origin(placement, joint.querySelector("origin"));
    const rotation = new THREE.Group();
    const parent = links.get(joint.querySelector("parent").getAttribute("link"));
    const child = links.get(joint.querySelector("child").getAttribute("link"));
    parent.add(placement);
    placement.add(rotation);
    rotation.add(child);
    joints.set(joint.getAttribute("name"), {
      rotation, axis: new THREE.Vector3(...vector(joint.querySelector("axis")?.getAttribute("xyz"), "1 0 0")),
    });
  }
  await Promise.all(pending);
  const group = links.get("base_link");
  return {
    group,
    setJoints(degrees) {
      urdfAngles(degrees).forEach((angle, i) => {
        const joint = joints.get(`joint_${i + 1}`);
        joint.rotation.quaternion.setFromAxisAngle(joint.axis, angle);
      });
      group.updateMatrixWorld(true);
    },
    cupPosition() {
      const point = links.get("cup_tip").getWorldPosition(new THREE.Vector3());
      return links.get("fanuc_world").worldToLocal(point).multiplyScalar(1000);
    },
  };
}
