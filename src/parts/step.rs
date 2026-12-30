//! Writes solids to a STEP file, which CAD programs open.

use std::fmt::Write;

use super::loft::{Edge, Frame, Loft, Point, Section};

/// The text of a STEP file with one part. Its solids have names, and its unit is the millimetre.
pub(super) fn write<'a>(
    product: &str,
    solids: impl Iterator<Item = (&'a str, &'a Loft, &'a Frame)>,
) -> String {
    let mut file = File::default();
    let origin = file.axes([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let mut items = vec![origin];
    items.extend(solids.map(|(name, solid, frame)| file.solid(name, solid, frame)));
    file.product(product, &items);
    format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\n\
         FILE_NAME('{product}','',(''),(''),'mainspar','mainspar','');\n\
         FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));\nENDSEC;\nDATA;\n\
         {}ENDSEC;\nEND-ISO-10303-21;\n",
        file.text
    )
}

/// Number of an entity in the file.
type Id = usize;

#[derive(Default)]
struct File {
    text: String,
    count: Id,
}

impl File {
    fn add(&mut self, entity: impl AsRef<str>) -> Id {
        self.count += 1;
        writeln!(self.text, "#{}={};", self.count, entity.as_ref())
            .expect("a string takes any text");
        self.count
    }

    /// `at` is in metres.
    fn point(&mut self, at: [f64; 3]) -> Id {
        let at = at.map(|metres| 1000.0 * metres);
        self.add(format!("CARTESIAN_POINT('',{})", reals(&at)))
    }

    fn direction(&mut self, along: [f64; 3]) -> Id {
        self.add(format!("DIRECTION('',{})", reals(&along)))
    }

    fn axes(&mut self, at: [f64; 3], z: [f64; 3], x: [f64; 3]) -> Id {
        let (at, z, x) = (self.point(at), self.direction(z), self.direction(x));
        self.add(format!("AXIS2_PLACEMENT_3D('',#{at},#{z},#{x})"))
    }

    fn vertex(&mut self, at: [f64; 3]) -> Id {
        let point = self.point(at);
        self.add(format!("VERTEX_POINT('',#{point})"))
    }

    /// The curve of an edge at one section, or straight from one section to the next.
    fn edge(&mut self, control: &[[f64; 3]], ends: [Id; 2]) -> Id {
        let points: Vec<_> = control.iter().map(|&at| self.point(at)).collect();
        let (degree, [counts, knots]) = degree_and_knots(points.len());
        let curve = self.add(format!(
            "B_SPLINE_CURVE_WITH_KNOTS('',{degree},{},.UNSPECIFIED.,.F.,.F.,{counts},{knots},.UNSPECIFIED.)",
            list(&points)
        ));
        let [from, to] = ends;
        self.add(format!("EDGE_CURVE('',#{from},#{to},#{curve},.T.)"))
    }

    fn face(&mut self, surface: Id, loops: &[Vec<(Id, bool)>]) -> Id {
        let mut bounds = Vec::new();
        for (index, edges) in loops.iter().enumerate() {
            let edges: Vec<_> = edges
                .iter()
                .map(|&(edge, forward)| {
                    self.add(format!("ORIENTED_EDGE('',*,*,#{edge},{})", flag(forward)))
                })
                .collect();
            let closed = self.add(format!("EDGE_LOOP('',{})", list(&edges)));
            let kind = if index == 0 {
                "FACE_OUTER_BOUND"
            } else {
                "FACE_BOUND"
            };
            bounds.push(self.add(format!("{kind}('',#{closed},.T.)")));
        }
        self.add(format!(
            "ADVANCED_FACE('',{},#{surface},.T.)",
            list(&bounds)
        ))
    }

    fn solid(&mut self, name: &str, solid: &Loft, frame: &Frame) -> Id {
        let sections = &solid.0;
        let cuts: Vec<_> = sections
            .iter()
            .map(|section| self.cut(section, frame))
            .collect();
        let mut faces = Vec::new();
        for (index, pair) in sections.windows(2).enumerate() {
            for l in 0..pair[0].loops.len() {
                let [near, far] = [&cuts[index][l], &cuts[index + 1][l]];
                let [from, to] = [&pair[0], &pair[1]];
                let count = near.len();
                let rails: Vec<_> = (0..count)
                    .map(|e| {
                        let ends = [
                            from.place(from.loops[l][e].start(), frame),
                            to.place(to.loops[l][e].start(), frame),
                        ];
                        self.edge(&ends, [near[e].start, far[e].start])
                    })
                    .collect();
                for e in 0..count {
                    let edges = [from, to].map(|section| (section, &section.loops[l][e]));
                    let surface = self.surface(edges, frame);
                    let next = rails[(e + 1) % count];
                    let around = vec![
                        (near[e].id, false),
                        (rails[e], true),
                        (far[e].id, true),
                        (next, false),
                    ];
                    faces.push(self.face(surface, &[around]));
                }
            }
        }
        // Both ends are flat, and look away from the solid.
        for (index, forward) in [(0, true), (sections.len() - 1, false)] {
            let out = if forward { -1.0 } else { 1.0 };
            let axes = self.axes(
                frame.point([0.0, sections[index].y, 0.0]),
                frame.turn([0.0, out, 0.0]),
                frame.turn([1.0, 0.0, 0.0]),
            );
            let plane = self.add(format!("PLANE('',#{axes})"));
            let loops: Vec<Vec<_>> = cuts[index]
                .iter()
                .map(|edges| {
                    let mut edges: Vec<_> = edges.iter().map(|edge| (edge.id, forward)).collect();
                    if !forward {
                        edges.reverse();
                    }
                    edges
                })
                .collect();
            faces.push(self.face(plane, &loops));
        }
        let shell = self.add(format!("CLOSED_SHELL('',{})", list(&faces)));
        self.add(format!("MANIFOLD_SOLID_BREP('{name}',#{shell})"))
    }

    /// The edges of each loop of a section.
    fn cut(&mut self, section: &Section, frame: &Frame) -> Vec<Vec<CutEdge>> {
        let mut cut = Vec::new();
        for edges in &section.loops {
            let starts: Vec<_> = edges
                .iter()
                .map(|edge| self.vertex(section.place(edge.start(), frame)))
                .collect();
            let drawn = edges.iter().enumerate().map(|(e, edge)| {
                let control: Vec<_> = section.control(edge, frame);
                let id = self.edge(&control, [starts[e], starts[(e + 1) % starts.len()]]);
                CutEdge {
                    id,
                    start: starts[e],
                }
            });
            cut.push(drawn.collect());
        }
        cut
    }

    /// Between an edge of one section and the same edge of the next, facing away from the solid.
    fn surface(&mut self, edges: [(&Section, &Edge); 2], frame: &Frame) -> Id {
        let controls = edges.map(|(section, edge)| section.control(edge, frame));
        let (degree, [counts, knots]) = degree_and_knots(controls[0].len());
        let [first, second] = controls.map(|control| {
            let row: Vec<_> = control.into_iter().map(|at| self.point(at)).collect();
            list(&row)
        });
        self.add(format!(
            "B_SPLINE_SURFACE_WITH_KNOTS('',1,{degree},({first},{second}),.UNSPECIFIED.,.F.,.F.,.F.,\
             (2,2),{counts},(0.,1.),{knots},.UNSPECIFIED.)"
        ))
    }

    fn product(&mut self, name: &str, items: &[Id]) {
        let length = self.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        let angle = self.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        let solid_angle = self.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
        let accuracy = self.add(format!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#{length},'distance_accuracy_value','')"
        ));
        let context = self.add(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{accuracy}))\
             GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solid_angle}))REPRESENTATION_CONTEXT('',''))"
        ));
        let shape = self.add(format!(
            "ADVANCED_BREP_SHAPE_REPRESENTATION('{name}',{},#{context})",
            list(items)
        ));
        let application = self.add("APPLICATION_CONTEXT('automotive design')");
        self.add(format!(
            "APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{application})"
        ));
        let discipline = self.add(format!("PRODUCT_CONTEXT('',#{application},'mechanical')"));
        let product = self.add(format!("PRODUCT('{name}','{name}','',(#{discipline}))"));
        self.add(format!(
            "PRODUCT_RELATED_PRODUCT_CATEGORY('part','',(#{product}))"
        ));
        let formation = self.add(format!("PRODUCT_DEFINITION_FORMATION('','',#{product})"));
        let stage = self.add(format!(
            "PRODUCT_DEFINITION_CONTEXT('part definition',#{application},'design')"
        ));
        let definition = self.add(format!(
            "PRODUCT_DEFINITION('design','',#{formation},#{stage})"
        ));
        let defined = self.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{definition})"));
        self.add(format!(
            "SHAPE_DEFINITION_REPRESENTATION(#{defined},#{shape})"
        ));
    }
}

struct CutEdge {
    id: Id,
    /// Its first vertex.
    start: Id,
}

impl Section {
    fn place(&self, [x, z]: Point, frame: &Frame) -> [f64; 3] {
        frame.point([x, self.y, z])
    }

    /// A line needs only its ends.
    fn control(&self, edge: &Edge, frame: &Frame) -> Vec<[f64; 3]> {
        let place = |point| self.place(point, frame);
        if edge.is_line() {
            vec![place(edge.start()), place(edge.end())]
        } else {
            edge.0.iter().map(|&point| place(point)).collect()
        }
    }
}

/// Of a line with two control points, or of an [`Edge`] with more. The knots come as how often
/// each one counts, and its value.
fn degree_and_knots(points: usize) -> (usize, [String; 2]) {
    if points == 2 {
        return (1, ["(2,2)".to_owned(), "(0.,1.)".to_owned()]);
    }
    let pieces = points / 2 - 1;
    let counts = (0..=pieces).map(|knot| {
        if knot == 0 || knot == pieces {
            "4"
        } else {
            "2"
        }
    });
    let knots = (0..=pieces).map(|knot| format!("{knot}."));
    let joined = |all: Vec<String>| format!("({})", all.join(","));
    (
        3,
        [
            joined(counts.map(str::to_owned).collect()),
            joined(knots.collect()),
        ],
    )
}

fn flag(value: bool) -> &'static str {
    if value { ".T." } else { ".F." }
}

fn list(ids: &[Id]) -> String {
    let ids: Vec<_> = ids.iter().map(|id| format!("#{id}")).collect();
    format!("({})", ids.join(","))
}

/// A STEP number always has a point.
fn reals(values: &[f64]) -> String {
    let values: Vec<_> = values.iter().map(|value| format!("{value:.8}")).collect();
    format!("({})", values.join(","))
}
