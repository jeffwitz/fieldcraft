fn main() {
    for p in std::env::args().skip(1) {
        let t = std::time::Instant::now();
        let data = std::fs::read_to_string(&p).unwrap();
        match fieldcraft_iga_step::hex::build(&data, 6.) {
            Ok((m, _)) => {
                println!("{} {} {} {} {} {} {} {:?}", p, m.elements.len(), m.nodes.len(), m.fraction, m.minimum, m.ratio, m.low, t.elapsed())
            }
            Err(e) => println!("{p} ERROR {e}"),
        }
    }
}
