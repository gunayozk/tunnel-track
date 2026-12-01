import { readFile, stat } from 'node:fs/promises'
import { createServer } from 'node:http'
import { extname, resolve, sep } from 'node:path'
import { fileURLToPath } from 'node:url'

const host = '127.0.0.1'
const port = Number(process.env.PORT ?? 5173)
const root = fileURLToPath(new URL('../dist/', import.meta.url))
const types = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.txt': 'text/plain; charset=utf-8',
}

try {
  await stat(resolve(root, 'index.html'))
} catch {
  console.error('Browser build is missing. Run npm run build:site first.')
  process.exit(1)
}

const server = createServer(async (request, response) => {
  if (request.method !== 'GET' && request.method !== 'HEAD') {
    response.writeHead(405, { Allow: 'GET, HEAD' }).end()
    return
  }
  try {
    const url = new URL(request.url, 'http://127.0.0.1')
    const path = resolve(root, '.' + decodeURIComponent(url.pathname === '/' ? '/index.html' : url.pathname))
    const type = types[extname(path)]
    if (!path.startsWith(resolve(root) + sep) || !type) {
      response.writeHead(404).end()
      return
    }
    const data = await readFile(path)
    response.writeHead(200, { 'Content-Type': type, 'Cache-Control': 'no-store', 'Content-Length': data.length })
    response.end(request.method === 'HEAD' ? undefined : data)
  } catch (error) {
    response.writeHead(error instanceof URIError ? 400 : error.code === 'ENOENT' ? 404 : 500).end()
  }
})
server.on('error', (error) => {
  console.error('Local preview could not start:', error.message)
  process.exitCode = 1
})
server.listen(port, host, () => console.log('Local  http://' + host + ':' + server.address().port))
