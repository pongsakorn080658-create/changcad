// ChangCAD - the SketchUp extension that reads a .ccsu file (File > Import > ChangCAD): a group per part and per piece,
// a tag per kind, every flat face whole with its holes. Written out as a .rbz (a zip SketchUp's Extension Manager
// installs) next to an export, so nothing has to be fetched.
#include "MeshImport.h"

#include <QByteArray>
#include <QSaveFile>

namespace {

const char* kLoader = R"RB(# ChangCAD Import - loader (SketchUp extension)
require 'sketchup.rb'
require 'extensions.rb'

module ChangCAD
  module Import
    unless file_loaded?(__FILE__)
      ext = SketchupExtension.new('ChangCAD Import', 'changcad_import/main')
      ext.description = 'File > Import > ChangCAD (*.ccsu): a group per part and per piece, a tag per kind (mullion, transom, glass ...), flat faces whole with their holes.'
      ext.version = '1.0.0'
      ext.creator = 'ChangCAD'
      Sketchup.register_extension(ext, true)
      file_loaded(__FILE__)
    end
  end
end
)RB";

const char* kMain = R"RB(# ChangCAD Import - reads a .ccsu file written by ChangCAD (JSON, millimetres)
require 'sketchup.rb'
require 'json'

module ChangCAD
  module Import
    MM = 1.0 / 25.4

    def self.color(a)
      Sketchup::Color.new(a[0].to_i, a[1].to_i, a[2].to_i)
    end

    # the triangles of one curved face: the lines between them soft and smooth
    def self.soften(sets)
      sets.each do |faces|
        next if faces.size < 2
        mine = {}
        faces.each { |f| mine[f] = true if f && f.valid? }
        mine.keys.each do |f|
          f.edges.each do |e|
            fs = e.faces
            next unless fs.size == 2 && mine[fs[0]] && mine[fs[1]]
            e.soft = true
            e.smooth = true
          end
        end
      end
    end

    # which way a loop faces (its points in order, right hand rule)
    def self.normal(pts)
      x = y = z = 0.0
      pts.each_with_index do |p, i|
        q = pts[(i + 1) % pts.size]
        x += (p.y - q.y) * (p.z + q.z)
        y += (p.z - q.z) * (p.x + q.x)
        z += (p.x - q.x) * (p.y + q.y)
      end
      Geom::Vector3d.new(x, y, z)
    end

    def self.piece(ents, pc)
      v = pc['v']
      pts = Array.new(v.size / 3) { |i| Geom::Point3d.new(v[3 * i] * MM, v[3 * i + 1] * MM, v[3 * i + 2] * MM) }
      ft = pc['ft'] || {}
      sets = []
      made = []  # each face with the way it should face (out of the solid): SketchUp may turn faces on the ground over
      add = lambda do |maker, loop_pts, holes|
        begin
          f = holes.empty? ? maker.add_face(loop_pts) : maker.add_face(loop_pts, holes: holes)
          made << [f, normal(loop_pts)] if f
          f
        rescue StandardError
          nil
        end
      end
      tri = lambda do |maker, list, set|
        list.each_slice(3) do |a, c, d|
          f = add.call(maker, [pts[a], pts[c], pts[d]], [])
          set << f if f
        end
      end
      if ents.respond_to?(:build)
        ents.build do |b|
          pc['f'].each_with_index do |loops, i|
            holes = loops[1..-1].map { |l| l.map { |k| pts[k] } }
            next if add.call(b, loops[0].map { |k| pts[k] }, holes)
            set = []
            tri.call(b, ft[i.to_s] || [], set)
            sets << set
          end
          pc['c'].each do |list|
            set = []
            tri.call(b, list, set)
            sets << set
          end
        end
      else
        # SketchUp before 2022: one face at a time, a hole by drawing its face and erasing it
        pc['f'].each_with_index do |loops, i|
          face = add.call(ents, loops[0].map { |k| pts[k] }, [])
          if face.nil?
            set = []
            tri.call(ents, ft[i.to_s] || [], set)
            sets << set
            next
          end
          loops[1..-1].each do |l|
            hole = (ents.add_face(l.map { |k| pts[k] }) rescue nil)
            hole.erase! if hole && hole.valid? && hole != face
          end
        end
        pc['c'].each do |list|
          set = []
          tri.call(ents, list, set)
          sets << set
        end
      end
      made.each { |f, n| f.reverse! if f.valid? && n.length > 0 && f.normal.dot(n) < 0 }
      soften(sets)
    end

    def self.run(path)
      data = JSON.parse(File.read(path, mode: 'r:UTF-8'))
      model = Sketchup.active_model
      model.start_operation('ChangCAD Import', true)
      begin
        mats = (data['materials'] || []).map do |m|
          mat = model.materials[m['name']]
          unless mat
            mat = model.materials.add(m['name'])
            mat.color = color(m['rgba'])
            a = m['rgba'][3].to_i
            mat.alpha = a / 255.0 if a < 255
          end
          mat
        end
        tags = {}
        (data['tags'] || []).each do |t|
          tag = model.layers[t['name']]
          unless tag
            tag = model.layers.add(t['name'])
            tag.color = color(t['rgba']) if tag.respond_to?(:color=)
          end
          tags[t['name']] = tag
        end
        ents = model.active_entities
        made = 0
        (data['parts'] || []).each do |part|
          pieces = part['pieces'] || []
          holder = ents
          if pieces.size > 1
            pg = ents.add_group
            pg.name = part['name'].to_s
            holder = pg.entities
          end
          pieces.each do |pc|
            g = holder.add_group
            g.name = pc['name'].to_s
            tag = tags[pc['tag']]
            g.layer = tag if tag
            mat = mats[pc['mat'].to_i]
            g.material = mat if mat
            piece(g.entities, pc)
            made += 1
          end
        end
        model.commit_operation
        Sketchup.status_text = "ChangCAD: #{made} pieces"
        true
      rescue StandardError => e
        model.abort_operation
        UI.messagebox("ChangCAD Import: #{e.message}")
        false
      end
    end

    class Importer < Sketchup::Importer
      def description
        'ChangCAD (*.ccsu)'
      end

      def file_extension
        'ccsu'
      end

      def id
        'com.changcad.import.ccsu'
      end

      def supports_options?
        false
      end

      def load_file(path, status)
        ChangCAD::Import.run(path) ? 0 : 1
      end
    end

    unless file_loaded?(__FILE__)
      Sketchup.register_importer(Importer.new)
      file_loaded(__FILE__)
    end
  end
end
)RB";

quint32 crc32(const QByteArray& d) {
  static quint32 table[256];
  static bool made = false;
  if (!made) {
    for (quint32 i = 0; i < 256; ++i) {
      quint32 c = i;
      for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
      table[i] = c;
    }
    made = true;
  }
  quint32 c = 0xFFFFFFFFu;
  for (char ch : d) c = table[(c ^ quint8(ch)) & 0xFF] ^ (c >> 8);
  return c ^ 0xFFFFFFFFu;
}
void le16(QByteArray& o, quint32 v) { o += char(v & 0xFF), o += char((v >> 8) & 0xFF); }
void le32(QByteArray& o, quint32 v) { le16(o, v & 0xFFFF), le16(o, v >> 16); }

// a zip with its files stored as they are (SketchUp's .rbz)
QByteArray zip(const QVector<QPair<QByteArray, QByteArray>>& files) {
  QByteArray o, dir;
  for (const auto& [name, data] : files) {
    const quint32 at = quint32(o.size()), crc = crc32(data), n = quint32(data.size());
    auto head = [&](QByteArray& h, bool central) {
      le32(h, central ? 0x02014b50 : 0x04034b50);
      if (central) le16(h, 20);  // made by
      le16(h, 20), le16(h, 0x0800), le16(h, 0), le16(h, 0), le16(h, 0x21);  // version, UTF-8 names, stored, time, date
      le32(h, crc), le32(h, n), le32(h, n), le16(h, quint32(name.size())), le16(h, 0);
      if (central) le16(h, 0), le16(h, 0), le16(h, 0), le32(h, 0), le32(h, at);
      h += name;
    };
    head(o, false);
    o += data;
    head(dir, true);
  }
  const quint32 dirAt = quint32(o.size());
  o += dir;
  le32(o, 0x06054b50), le16(o, 0), le16(o, 0), le16(o, quint32(files.size())), le16(o, quint32(files.size()));
  le32(o, quint32(dir.size())), le32(o, dirAt), le16(o, 0);
  return o;
}

}  // namespace

namespace MeshImport {

bool writeSketchUpExtension(const QString& path, QString* err) {
  QSaveFile f(path);
  if (!f.open(QIODevice::WriteOnly)) {
    if (err) *err = f.errorString();
    return false;
  }
  f.write(zip({{"changcad_import.rb", kLoader}, {"changcad_import/main.rb", kMain}}));
  if (f.commit()) return true;
  if (err) *err = f.errorString();
  return false;
}

}  // namespace MeshImport
