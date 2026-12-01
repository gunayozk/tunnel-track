import * as THREE from './vendor/three.module.min.js'
import { APPROACH_M } from './core/scenarios/route.js'

const MINT = 0x6ce5bb
const AMBER = 0xffcd76
const TRAFFIC = [0x8f9ff2, 0xd98ca7, 0x77b5e0, 0xa595d9, 0xe0a487]
const SKY = 0x202f3d
const HALF_WIDTH = 4.3
const ROAD_TAIL_M = 660
const boxGeometry = new THREE.BoxGeometry()
const wheelGeometry = new THREE.CylinderGeometry(0.37, 0.37, 0.27, 12)
const carTire = new THREE.MeshStandardMaterial({ color: 0x10161d, roughness: 0.96 })
const carGlass = new THREE.MeshStandardMaterial({ color: 0x385367, metalness: 0.1, roughness: 0.2 })
const brakeLight = new THREE.MeshBasicMaterial({ color: 0xe76b64 })
const headlight = new THREE.MeshBasicMaterial({ color: 0xeafafa })

function point(route, s, offset, height) {
  const pose = route.poseAt(s)
  return new THREE.Vector3(pose.x_m - pose.tangent_z * offset, height, pose.z_m + pose.tangent_x * offset)
}

function strip(route, start, end, from, to, color) {
  const count = Math.max(1, Math.ceil((end - start) / 4))
  const positions = []
  const indices = []
  for (let index = 0; index <= count; index++) {
    const s = start + (end - start) * index / count
    positions.push(...point(route, s, ...from), ...point(route, s, ...to))
    if (index < count) {
      const a = index * 2
      indices.push(a, a + 1, a + 2, a + 2, a + 1, a + 3)
    }
  }
  const geometry = new THREE.BufferGeometry()
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3))
  geometry.setIndex(indices)
  geometry.computeVertexNormals()
  return new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color, side: THREE.DoubleSide, roughness: 0.96 }))
}

function box(group, material, scale, position) {
  const mesh = new THREE.Mesh(boxGeometry, material)
  mesh.scale.set(...scale)
  mesh.position.set(...position)
  group.add(mesh)
  return mesh
}

function car(color) {
  const group = new THREE.Group()
  const paint = new THREE.MeshStandardMaterial({ color, metalness: 0.18, roughness: 0.37 })
  box(group, paint, [4.65, 0.58, 2.08], [0, 0.69, 0])
  box(group, paint, [2.35, 0.21, 1.7], [-0.32, 1.55, 0])
  box(group, carGlass, [2.25, 0.47, 1.61], [-0.32, 1.22, 0])
  for (const side of [-1, 1]) {
    box(group, brakeLight, [0.08, 0.145, 0.52], [-2.34, 0.78, side * 0.65])
    box(group, headlight, [0.08, 0.145, 0.52], [2.34, 0.78, side * 0.65])
    for (const axle of [-1.47, 1.47]) {
      const wheel = new THREE.Mesh(wheelGeometry, carTire)
      wheel.rotation.x = Math.PI / 2
      wheel.position.set(axle, 0.38, side * 1)
      group.add(wheel)
    }
  }
  return group
}

function repeated(route, positions, offset, height, scale, color, luminous = false) {
  const material = luminous ? new THREE.MeshBasicMaterial({ color }) : new THREE.MeshStandardMaterial({ color })
  const mesh = new THREE.InstancedMesh(boxGeometry, material, positions.length)
  const instance = new THREE.Object3D()
  instance.scale.set(...scale)
  positions.forEach((s, index) => {
    instance.position.copy(point(route, s, offset, height))
    instance.rotation.y = route.orientationAt(s).heading_rad
    instance.updateMatrix()
    mesh.setMatrixAt(index, instance.matrix)
  })
  return mesh
}

function label(text, accent, worldWidth) {
  const canvas = document.createElement('canvas')
  canvas.width = 512
  canvas.height = 112
  const context = canvas.getContext('2d')
  context.fillStyle = '#17252f'
  context.fillRect(0, 0, canvas.width, canvas.height)
  context.strokeStyle = accent
  context.lineWidth = 7
  context.strokeRect(5, 5, canvas.width - 10, canvas.height - 10)
  context.fillStyle = accent
  context.font = 'bold 55px system-ui'
  context.textBaseline = 'middle'
  context.textAlign = 'center'
  context.fillText(text, 256, 57, 472)
  const texture = new THREE.CanvasTexture(canvas)
  texture.colorSpace = THREE.SRGBColorSpace
  const sign = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, depthTest: false }))
  sign.scale.set(worldWidth, worldWidth * canvas.height / canvas.width, 1)
  return sign
}

function portal(route, s, words, concrete) {
  const frame = new THREE.Group()
  frame.position.copy(point(route, s, 0, 0))
  frame.rotation.y = route.orientationAt(s).heading_rad
  box(frame, concrete, [2, 5.5, 1.3], [0, 2.75, -4.6])
  box(frame, concrete, [2, 2.4, 1.3], [0, 1.2, 4.6])
  box(frame, concrete, [2, 0.7, 3.6], [0, 5.25, -3])
  const sign = label(words, '#e2ecf4', 11.5)
  sign.position.set(0, 6.9, -1.8)
  frame.add(sign)
  return frame
}

function tunnel(route) {
  const length = route.length_m
  const group = new THREE.Group()
  const start = -APPROACH_M - 120
  const end = length + ROAD_TAIL_M
  group.add(
    strip(route, start, end, [-12, -0.14], [12, -0.14], 0x536473),
    strip(route, start, end, [-HALF_WIDTH, 0.015], [HALF_WIDTH, 0.015], 0x28323a),
    strip(route, 0, length, [-4.55, 0.1], [-4.55, 4.25], 0x5b6b79),
    strip(route, 0, length, [-4.55, 4.25], [-3.05, 5.12], 0x66798b),
    strip(route, 0, length, [-3.05, 5.12], [-1.6, 5.12], 0x556a7b),
    strip(route, 0, length, [-4.58, 1.18], [-4.58, 1.33], 0x75b7af),
    strip(route, start, end, [-3.32, 0.037], [-3.23, 0.037], 0xc0ccd2),
    strip(route, start, end, [3.23, 0.037], [3.32, 0.037], 0xc0ccd2),
  )
  const joints = Array.from({ length: Math.floor(length / 15) }, (_, index) => index * 15 + 7)
  group.add(
    repeated(route, joints, -4.46, 2.1, [0.25, 4.18, 0.39], 0x8999a5),
    repeated(route, joints, -2, 5.02, [3.4, 0.09, 0.3], 0xbde9e7, true),
    repeated(route, joints.filter((s) => Math.abs(s - route.exit_m) > 8), 4.08, 0.43, [0.32, 0.86, 0.3], 0x8193a3),
  )
  const concrete = new THREE.MeshStandardMaterial({ color: 0x8c9ba6 })
  group.add(portal(route, 0, 'TUNNEL ENTRY', concrete), portal(route, length, 'FAR PORTAL', concrete))

  const exit = new THREE.Group()
  exit.position.copy(point(route, route.exit_m, 0, 0))
  exit.rotation.y = route.orientationAt(route.exit_m).heading_rad
  const exitSurface = new THREE.MeshStandardMaterial({ color: 0x333f48 })
  const exitAccent = new THREE.MeshBasicMaterial({ color: AMBER })
  box(exit, exitSurface, [7.5, 0.12, 13], [0, -0.045, 10.7])
  box(exit, exitAccent, [0.15, 0.03, 12.8], [-3.6, 0.045, 10.7])
  box(exit, exitAccent, [0.15, 0.03, 12.8], [3.6, 0.045, 10.7])
  box(exit, concrete, [0.3, 3.8, 0.3], [3.5, 1.9, 6.9])
  const sign = label('SIDE EXIT', '#ffcd76', 9)
  sign.position.set(0, 4.2, 7)
  exit.add(sign)
  group.add(exit)
  return group
}

function dispose(group) {
  const materials = new Set()
  group.traverse((object) => {
    if (object.geometry && object.geometry !== boxGeometry && object.geometry !== wheelGeometry) object.geometry.dispose()
    const material = object.material
    if (material && ![carTire, carGlass, brakeLight, headlight].includes(material)) {
      materials.add(material)
    }
    if (object.isInstancedMesh) object.dispose()
  })
  for (const material of materials) {
    material.map?.dispose()
    material.dispose()
  }
}

export class TunnelScene {
  constructor(canvas, trueTag, estimateTag) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true })
    this.renderer.setClearColor(SKY)
    this.scene = new THREE.Scene()
    this.scene.fog = new THREE.Fog(SKY, 125, 325)
    this.scene.add(new THREE.HemisphereLight(0xe8f4ff, 0x657578, 2.4))
    const sun = new THREE.DirectionalLight(0xffecd6, 2.2)
    sun.position.set(10, 45, 25)
    this.scene.add(sun)
    this.camera = new THREE.PerspectiveCamera(43, 1, 0.2, 385)
    this.trueTag = trueTag
    this.estimateTag = estimateTag
  }

  setRoute(route, trafficCount) {
    if (this.group) {
      this.scene.remove(this.group)
      dispose(this.group)
    }
    this.route = route
    this.group = tunnel(route)
    const grid = new THREE.GridHelper(350, 70, 0x334653, 0x334653)
    grid.position.y = -0.2
    this.grid = grid
    this.ego = car(MINT)
    this.traffic = TRAFFIC.slice(0, trafficCount).map(car)
    this.estimate = new THREE.Mesh(
      new THREE.OctahedronGeometry(1.16),
      new THREE.MeshBasicMaterial({ color: AMBER, wireframe: true, depthTest: false }),
    )
    const post = new THREE.Mesh(
      new THREE.CylinderGeometry(0.055, 0.055, 2.75, 8),
      new THREE.MeshBasicMaterial({ color: AMBER }),
    )
    post.position.y = -2.04
    this.estimate.add(post)
    this.group.add(grid, this.ego, ...this.traffic, this.estimate)
    this.scene.add(this.group)
  }

  dispose() {
    if (this.group) dispose(this.group)
    this.renderer.dispose()
  }

  draw({ ego, traffic, estimate }) {
    const canvas = this.renderer.domElement
    const width = canvas.clientWidth
    const height = canvas.clientHeight
    const pixelRatio = Math.min(window.devicePixelRatio || 1, 2)
    if (!width || !height) return false
    const sizeKey = [width, height, pixelRatio].join('/')
    if (this.sizeKey !== sizeKey) {
      this.sizeKey = sizeKey
      this.renderer.setPixelRatio(pixelRatio)
      this.renderer.setSize(width, height, false)
      this.camera.aspect = width / height
      this.camera.fov = width < 480 ? 49 : 43
      this.camera.updateProjectionMatrix()
    }

    const pose = this.route.poseAt(ego)
    const direction = new THREE.Vector3(pose.tangent_x, 0, pose.tangent_z)
    const side = new THREE.Vector3(-pose.tangent_z, 0, pose.tangent_x)
    const center = new THREE.Vector3(pose.x_m, 0, pose.z_m)
    this.camera.position.copy(center).addScaledVector(direction, -29).addScaledVector(side, 20)
    this.camera.position.y = 24
    this.camera.lookAt(center.clone().addScaledVector(direction, 23))
    this.camera.updateMatrixWorld()
    this.grid.position.x = Math.round(center.x / 5) * 5
    this.grid.position.z = Math.round(center.z / 5) * 5

    this.place(this.ego, ego)
    this.traffic.forEach((carObject, index) => this.place(carObject, traffic[index]))
    this.estimate.visible = estimate !== null
    if (this.estimate.visible) this.estimate.position.copy(point(this.route, estimate, 0, 3.4))
    this.renderer.render(this.scene, this.camera)

    this.tag(this.trueTag, point(this.route, ego, 0, 2.15), width, height, -16)
    const onScreen = estimate !== null &&
      this.tag(this.estimateTag, point(this.route, estimate, 0, 5.2), width, height, 21)
    this.estimateTag.hidden = !onScreen
    return onScreen
  }

  place(object, distance) {
    const pose = this.route.poseAt(distance)
    object.position.set(pose.x_m, 0.04, pose.z_m)
    object.rotation.y = pose.heading_rad
  }

  tag(element, vector, width, height, shift) {
    const projected = vector.project(this.camera)
    const x = (projected.x + 1) * width / 2
    const y = (1 - projected.y) * height / 2
    const visible = projected.z >= -1 && projected.z <= 1 && x >= 12 && x <= width - 12 && y >= 12 && y <= height - 12
    element.hidden = !visible
    if (visible) {
      element.style.left = Math.min(width - 45, Math.max(45, x + shift)) + 'px'
      element.style.top = Math.max(24, y) + 'px'
    }
    return visible
  }
}
