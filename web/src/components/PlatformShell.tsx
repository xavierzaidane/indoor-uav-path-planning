import type { ReactNode } from 'react'
import type { ProjectId } from '../lib/projectRoute'

interface Props {
  activeProject: ProjectId
  onSelectProject: (project: ProjectId) => void
  children: ReactNode
}

export default function PlatformShell({ children }: Props) {
  return (
    <main className="relative h-screen w-screen overflow-hidden bg-[#0B0E11] text-slate-100 select-none">
      {children}
    </main>
  )
}
