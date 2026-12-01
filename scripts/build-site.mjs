import { copyFile, cp, mkdir, stat } from 'node:fs/promises'

const root = new URL('../', import.meta.url)
const output = new URL('dist/', root)
const vendor = new URL('vendor/', output)
const three = new URL('node_modules/three/', root)
const assets = [
  ['build/three.module.min.js', 'three.module.min.js'],
  ['build/three.core.min.js', 'three.core.min.js'],
  ['LICENSE', 'three-LICENSE.txt'],
]

try {
  await Promise.all(assets.map(([source]) => stat(new URL(source, three))))
} catch (error) {
  if (error.code === 'ENOENT') {
    throw new Error('Three.js files are missing. Run npm ci before building the site.', { cause: error })
  }
  throw error
}

await mkdir(vendor, { recursive: true })
await Promise.all([
  cp(new URL('web/', root), output, { recursive: true }),
  cp(new URL('dist-core/', root), new URL('core/', output), { recursive: true }),
  ...assets.map(([source, destination]) => copyFile(new URL(source, three), new URL(destination, vendor))),
])
console.log('Built browser simulator in dist/')
